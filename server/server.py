# -*- coding: utf-8 -*-
"""The positioning server for the real system: the laptop end of the sink cable.

It runs exactly the decision logic the simulator runs (core.positioning.Brain).

Modes
    survey   build the radio map: stand in each cell centre, press Enter, the
             server averages the next N reports; writes an Excel workbook in the
             same layout the simulator reads and writes
    run      live positioning: reads the sink's reports, decides, keeps the
             sink's wake list up to date, logs everything, optionally plots
    replay   feed a recorded log back through the logic (no hardware)
    ping     check the sink is there

The sink is a serial port (--port COM5). --port SIM uses a software sink built
on the simulator instead, so every mode can be tried without hardware.

    python server.py ping   --port COM5
    python server.py survey --port COM5 --out my_map.xlsx
    python server.py run    --port COM5 --map my_map.xlsx --plot
    python server.py run    --port SIM  --map ../data/radiomap_thesis.xlsx
    python server.py replay --log logs/run_20260911_120000.jsonl --map my_map.xlsx

Options: --site site.json for your own coordinates (python server.py site
--out site.json writes the default one to edit); --samples 40 for the survey.
"""
import argparse
import datetime
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from core import config as C                  # noqa: E402
from core.positioning import Brain            # noqa: E402
from core.radiomap import RadioMap            # noqa: E402
from core.site import Site                    # noqa: E402

LOGS = os.path.join(HERE, "logs")


# ===================================================================== links
class SerialSink:
    """The real sink on a serial port."""

    def __init__(self, port, baud=115200):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        time.sleep(1.5)                         # ESP32 resets when the port opens
        self.ser.reset_input_buffer()

    def lines(self):
        while True:
            raw = self.ser.readline()
            if not raw:
                yield None
                continue
            try:
                yield json.loads(raw.decode("utf-8", "replace").strip())
            except ValueError:
                continue                        # a boot message or noise

    def send(self, text):
        self.ser.write((text + "\n").encode())

    def send_cmd(self, cmd):
        bits = 0
        for c in cmd["cells"]:
            bits |= 1 << (c - 1)
        self.send("CMD %d %d %d %X" % (cmd["seq"], cmd["tag"], cmd["mode"], bits))


class SimSink:
    """A software sink: the simulator plays the tag, the gateways and the
    anchors, and speaks the sink's JSON over an in-memory 'cable'. The server
    code path is exactly the serial one."""

    def __init__(self, site, rmap, rho=0.85, realtime=False):
        sys.path.insert(0, os.path.join(os.path.dirname(HERE), "simulator"))
        import engine as E
        self.E = E
        eng = E.Engine(site, rmap, rho=rho)
        self.eng = eng
        self.out = []
        self.cmd = dict(seq=0, tag=1, mode=0, cells=[])
        self.realtime = realtime
        sink = self

        def fake_server(rep, truth, t):
            ms = int(t * 1000)
            rounds = [[int(round(-dt * 1000)), r] for dt, r in rep["rounds"]]
            # where the tag really was at each round -- for scoring only
            tr = [[int(round(-dt * 1000)), round(float(x), 3), round(float(y), 3)]
                  for dt, (x, y, _) in sorted(truth.items())]
            sink.out.append({"t": "rep", "ms": ms, "tag": 1, "seq": 0,
                             "rx": int(rep["rx"]), "uwb": int(eng.mode == 1),
                             "gw": {str(k): v for k, v in rep["gw"].items()},
                             "rounds": rounds, "truth": [round(float(x), 2) for x in eng.pos],
                             "truth_rounds": tr})
            if rep["rx"]:                        # the sink answers at once
                c = dict(sink.cmd)
                eng.pending.append((t + 0.005 + C.WAKE_AIRTIME_S, "command", c))
                bits = sum(1 << (x - 1) for x in c["cells"])
                sink.out.append({"t": "cmdtx", "ms": ms + 150, "seq": c["seq"], "tag": 1,
                                 "mode": c["mode"], "cells": "0x%04X" % bits})
        eng._server = fake_server

    def lines(self):
        yield {"t": "hello", "role": "sink (simulated)"}
        while not self.eng.finished:
            while not self.out and not self.eng.finished:
                self.eng.step()
                if self.realtime:
                    time.sleep(E_DT)
            while self.out:
                yield self.out.pop(0)
        yield {"t": "end"}

    def send(self, text):
        pass

    def send_cmd(self, cmd):
        self.cmd = dict(cmd)


E_DT = 0.01


def open_link(args, site, rmap=None):
    if args.port.upper() == "SIM":
        if rmap is None:
            sys.path.insert(0, os.path.dirname(HERE))
            from core.radiomap import simulated_survey
            for *_, rmap in simulated_survey(site):
                pass
        return SimSink(site, rmap, rho=args.rho)
    return SerialSink(args.port)


# ===================================================================== decoding
def decode_report(msg):
    """Sink JSON -> the Brain's report. The sink's millisecond clock is the time
    base: consistent between reports, which is all the logic needs."""
    rounds = [(-age / 1000.0, {k: float(v) for k, v in rr.items()})
              for age, rr in msg.get("rounds", [])]
    return msg["ms"] / 1000.0, dict(rx=bool(msg.get("rx")),
                                    gw={int(k): int(v) for k, v in msg.get("gw", {}).items()},
                                    rounds=rounds)


def decode_cmd(msg):
    bits = int(msg["cells"], 16)
    return dict(seq=msg["seq"], tag=msg["tag"], mode=msg["mode"],
                cells=[c for c in range(1, 17) if bits >> (c - 1) & 1])


# ===================================================================== modes
def mode_ping(args):
    site = Site.load(args.site) if args.site else Site()
    link = open_link(args, site)
    link.send("PING")
    t0 = time.time()
    for msg in link.lines():
        if msg:
            print(msg)
            if msg.get("t") in ("pong", "hello"):
                print("sink is alive")
                return
        if time.time() - t0 > 5:
            print("no answer from the sink on %s" % args.port)
            return


def mode_survey(args):
    """Stand in each cell centre in turn; the server averages N reports there."""
    site = Site.load(args.site) if args.site else Site()
    link = open_link(args, site)
    rm = RadioMap(site)
    rm.source = "field survey %s, %d reports per cell" % (
        datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), args.samples)
    keys = [c.key for c in site.indoor] + [c.key for c in site.yard_cells] + list(site.refs)
    print("Survey: %d points. At each one stand in the centre, turn slowly while it "
          "collects %d reports (about %d s outdoors).\nType a key to jump (e.g. Z5, Y23, DO), "
          "Enter to take the next, 's' to skip, 'q' to finish.\n" % (len(keys), args.samples,
                                                                     args.samples))
    lines = link.lines()
    i = 0
    while i < len(keys):
        key = keys[i]
        where = site.refs.get(key) or (site.by_key[key].cx, site.by_key[key].cy)
        ans = input("[%d/%d] go to %s at (%.1f, %.1f) m and press Enter: "
                    % (i + 1, len(keys), key, where[0], where[1])).strip()
        if ans.lower() == "q":
            break
        if ans.lower() == "s":
            i += 1
            continue
        if ans:
            if ans.upper() in keys:
                i = keys.index(ans.upper())
                continue
            print("  unknown key")
            continue
        samples = []
        while len(samples) < args.samples:
            msg = next(lines)
            if not msg or msg.get("t") != "rep":
                continue
            vec = [float("nan")] * len(site.gateways)
            col = {g.id: j for j, g in enumerate(site.gateways)}
            for gid, rssi in msg.get("gw", {}).items():
                if int(gid) in col and rssi > C.FLOOR_DBM:
                    vec[col[int(gid)]] = float(rssi)
            samples.append(vec)
            print("\r  %s: %d / %d reports, gateways heard %d   " %
                  (key, len(samples), args.samples, sum(v == v for v in vec)), end="")
        rm.add(key, samples)
        print("\n  saved %s" % key)
        i += 1
    out = args.out or "radiomap_%s.xlsx" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    png = os.path.splitext(out)[0] + ".png"
    try:
        rm.figure().savefig(png, dpi=150, bbox_inches="tight")
    except Exception as ex:
        print("figure skipped:", ex)
        png = None
    rm.save_excel(out, figure_png=png)
    print("wrote %s (%d points)%s" % (out, len(rm), "" if not png else " and " + png))


def mode_run(args):
    site = Site.load(args.site) if args.site else Site()
    rm = RadioMap.load_excel(site, args.map)
    brain = Brain(site, rm, policy=args.policy, auto_command=False)
    link = open_link(args, site, rm)
    os.makedirs(LOGS, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log = open(os.path.join(LOGS, "run_%s.jsonl" % stamp), "w", encoding="utf-8")
    fixes = open(os.path.join(LOGS, "fixes_%s.csv" % stamp), "w", encoding="utf-8")
    fixes.write("t_s,kind,x_m,y_m,x_filt_m,y_filt_m,cell,state,truth_x,truth_y\n")
    plot = LivePlot(site) if args.plot else None
    print("map %s: %d fingerprints; indoor/outdoor threshold %.1f dB; logging to %s"
          % (rm.source, len(rm), brain.thr, LOGS))
    n = 0
    last_status = 0.0
    for msg in link.lines():
        if msg is None:
            continue
        log.write(json.dumps(msg) + "\n")
        kind = msg.get("t")
        if kind == "end":
            break
        if kind == "cmdtx":
            brain.command_sent(decode_cmd(msg), msg["ms"] / 1000.0)
            continue
        if kind != "rep":
            print(msg)
            continue
        t, rep = decode_report(msg)
        out = brain.on_report(rep, t)
        link.send_cmd(brain.next_command())     # the sink caches it for the next window
        truth = msg.get("truth", ["", ""])
        f = out["lora_fix"]
        if f:
            fixes.write("%.3f,lora,%.2f,%.2f,%.2f,%.2f,%s,%s,%s,%s\n" % (
                f["t"], f["x"], f["y"], f["xf"], f["yf"], f["key"], brain.fsm, *truth))
        tr = {round(t - age / 1000.0, 2): (x, y) for age, x, y in msg.get("truth_rounds", [])}
        for u in out["uwb_fixes"]:
            ut = tr.get(round(u["t"], 2), ("", ""))
            fixes.write("%.3f,uwb,%.3f,%.3f,%.3f,%.3f,Z%d,%s,%s,%s\n" % (
                u["t"], u["x"], u["y"], u["xf"], u["yf"], u["cell"], brain.fsm, *ut))
        n += 1
        if plot:
            plot.update(brain, out, truth)
        if time.time() - last_status > 0.5 or args.port.upper() == "SIM":
            last_status = time.time()
            if args.port.upper() != "SIM" or n % 20 == 0:
                print(status_line(brain, out, t))
        for ev in list(brain.events)[-3:]:
            pass
    log.close()
    fixes.close()
    print("\n%d reports processed; %d escalations. Logs in %s" % (n, brain.n_escalations, LOGS))
    for t, text in brain.events:
        print("  %8.2f  %s" % (t, text))


def status_line(b, out, t):
    fx = b.uwb_fix if b.fsm in ("ENTERING", "INDOOR", "LEAVING") else b.lora_fix
    pos = "(%.2f, %.2f)" % (fx["xf"], fx["yf"]) if fx else "—"
    z = b.zone["top"][0][0] if b.zone and b.fsm != "OUTDOOR" else "—"
    return ("t=%8.2f  %-8s D=%6.1f dB  cell %-4s wake %-12s  pos %s" % (
        t, b.fsm, b.D if b.D == b.D else float("nan"), z,
        ",".join("Z%d" % c for c in b.awake) or "-", pos))


def mode_replay(args):
    site = Site.load(args.site) if args.site else Site()
    rm = RadioMap.load_excel(site, args.map)
    brain = Brain(site, rm, policy=args.policy, auto_command=False)
    n = 0
    with open(args.log, encoding="utf-8") as f:
        for line in f:
            msg = json.loads(line)
            if msg.get("t") == "cmdtx":
                brain.command_sent(decode_cmd(msg), msg["ms"] / 1000.0)
            elif msg.get("t") == "rep":
                t, rep = decode_report(msg)
                out = brain.on_report(rep, t)
                n += 1
                if n % 10 == 0:
                    print(status_line(brain, out, t))
    print("%d reports replayed" % n)


class LivePlot:
    """A small live map: yard, building, woken cells, the fix."""

    def __init__(self, site):
        import matplotlib.pyplot as plt
        self.plt, self.site = plt, site
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(7, 7))
        self.last = 0

    def update(self, b, out, truth):
        if time.time() - self.last < 0.25:
            return
        self.last = time.time()
        ax, s = self.ax, self.site
        ax.clear()
        indoor = b.fsm in ("ENTERING", "INDOOR", "LEAVING")
        if indoor:
            ax.set_xlim(s.bx0 - 3, s.bx0 + s.bside + 3)
            ax.set_ylim(s.by0 - 3, s.by0 + s.bside + 3)
        else:
            ax.set_xlim(-3, s.yard + 3)
            ax.set_ylim(-3, s.yard + 3)
        ax.add_patch(self.plt.Rectangle((s.bx0, s.by0), s.bside, s.bside, fill=False))
        for c in s.indoor:
            ax.add_patch(self.plt.Rectangle((c.x0, c.y0), c.side, c.side, fill=c.num in b.awake,
                                            fc="#f8c9c9", ec="#90a4ae", lw=0.6))
        for g in s.gateways:
            ax.plot(g.x, g.y, "^", color="#b71c1c")
        fx = b.uwb_fix if indoor else b.lora_fix
        if fx:
            ax.plot(fx["xf"], fx["yf"], "o", color="#6a1b9a" if indoor else "#1a5fb4", ms=9)
        if truth and truth[0] != "":
            ax.plot(float(truth[0]), float(truth[1]), "k+", ms=12)
        ax.set_title("%s   wake list %s" % (b.fsm, ",".join("Z%d" % c for c in b.awake) or "-"))
        ax.set_aspect("equal")
        self.plt.pause(0.001)


# ===================================================================== main
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["ping", "survey", "run", "replay", "site"])
    ap.add_argument("--port", default="SIM", help="COM5, /dev/ttyUSB0, or SIM")
    ap.add_argument("--map", help="radio-map workbook (.xlsx)")
    ap.add_argument("--site", help="site.json with your coordinates")
    ap.add_argument("--out", help="output file (survey / site)")
    ap.add_argument("--log", help="a run_*.jsonl log to replay")
    ap.add_argument("--samples", type=int, default=40)
    ap.add_argument("--policy", default="lock", choices=["lock", "strict"])
    ap.add_argument("--rho", type=float, default=0.85, help="map age, SIM port only")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    if args.mode == "site":
        out = args.out or "site.json"
        Site().save(out)
        print("wrote %s -- edit the coordinates to match your site" % out)
    elif args.mode == "ping":
        mode_ping(args)
    elif args.mode == "survey":
        mode_survey(args)
    elif args.mode == "run":
        if not args.map:
            ap.error("run needs --map")
        mode_run(args)
    elif args.mode == "replay":
        if not (args.map and args.log):
            ap.error("replay needs --map and --log")
        mode_replay(args)


if __name__ == "__main__":
    main()
