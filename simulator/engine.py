# -*- coding: utf-8 -*-
"""The simulation: every node, every packet, every milliampere.

Time advances in 10 ms steps. In each step:

  * each of the 14 gateways beacons on its own, slightly different clock;
    a beacon reaches the tag only if the tag's single radio was on 433.0 MHz
    for the whole 31 ms, the beacon was above sensitivity, and no overlapping
    beacon came within 6 dB of it (capture) -- so collisions, half-duplex
    deafness and range all cost real packets
  * the tag reports on 434.5 MHz, once a second outdoors and ten times a second
    indoors; once a second it then listens for the downlink
  * the server (core.positioning.Brain -- the same code the real server runs)
    decides; the wake list goes out with a 110-symbol preamble that the
    type-A anchors' 100 ms channel sniff catches
  * anchors wake, wake their partners, range, and sleep again exactly as the
    command says; ranging uses the sigma(d) model of 4-10-2 plus a bias that
    persists for about a second, and extra delay through walls
  * every node's current is integrated from the measured table

Nothing here decides anything the server does not decide in the real system.
"""
import math
import os
import sys
from collections import defaultdict, deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from core import config as C                     # noqa: E402
from core.channel import RadioSite, mismatch_db  # noqa: E402
from core.positioning import Brain               # noqa: E402

DT = 0.01
WALK = 1.4
CAD_HIT = 0.97          # a 110-symbol preamble is caught by a 100 ms sniff this often
# distinct offsets, so no two gateways lock into a permanent collision
STAGGER_MS = [0, 37, 71, 23, 59, 11, 47, 83, 29, 67, 5, 41, 89, 17]


def default_path(site):
    """Round the yard, in through the door, every cell, out again."""
    s, h = site, site.cside / 2
    dx, dy = site.door

    def c(k):
        cc = s.cell(k)
        return (cc.cx, cc.cy)

    pts = [(15, 88), (85, 88), (88, 15), (20, 12), (dx, dy - 13), (dx, dy - 0.5),
           (dx, dy + 1.0)]
    for k in (2, 1, 5, 6, 7, 8, 12, 11, 10, 9, 13, 14, 15, 16, 12, 8, 4, 3, 2):
        pts.append(c(k))
    pts += [(dx, dy + 1.0), (dx, dy - 0.5), (dx, dy - 10), (25, 22)]
    pauses = {c(6): 4.0, c(11): 4.0, c(16): 4.0}
    return pts, pauses


class Path:
    def __init__(self, pts, pauses=None, speed=WALK):
        self.pts, self.pauses, self.speed = pts, pauses or {}, speed
        self.i, self.pos, self.wait, self.done = 1, np.array(pts[0], float), 0.0, False

    def step(self, dt):
        if self.done:
            return self.pos
        if self.wait > 0:
            self.wait -= dt
            return self.pos
        tgt = np.array(self.pts[self.i], float)
        d = tgt - self.pos
        n = float(np.hypot(*d))
        stepl = self.speed * dt
        if n <= stepl:
            self.pos = tgt
            self.wait = self.pauses.get(tuple(self.pts[self.i]), 0.0)
            self.i += 1
            if self.i >= len(self.pts):
                self.done = True
        else:
            self.pos = self.pos + d / n * stepl
        return self.pos

    @property
    def length(self):
        p = np.array(self.pts, float)
        return float(np.sum(np.hypot(*np.diff(p, axis=0).T)))


class Anchor:
    def __init__(self, a):
        self.a = a
        self.state = "sleep"         # sleep | waking | ranging
        self.ready_t = 0.0
        self.last_cmd = -1e9
        self.bias = 0.0
        self.mAs = 0.0


class Engine:
    def __init__(self, site, rmap, rho=0.85, firmware="prod", policy="lock",
                 seed=7, manual=False):
        self.site, self.rm = site, rmap
        self.rho, self.firmware, self.policy = rho, firmware, policy
        self.mis = mismatch_db(rho)
        self.rng = np.random.default_rng(seed)
        self.radio = RadioSite(site)                 # same fields as the survey
        self.brain = Brain(site, rmap, policy=policy)
        self.t = 0.0
        pts, pauses = default_path(site)
        self.path = Path(pts, pauses)
        self.manual = manual
        self.manual_v = np.zeros(2)
        self.pos = np.array(pts[0], float)
        self.trail = deque(maxlen=900)

        g = site.gateways
        self.gw_period = [C.BEACON_PERIOD_S + STAGGER_MS[i % 14] / 1000.0 for i in range(len(g))]
        self.gw_next = list(self.rng.uniform(0, 1.0, len(g)))
        self.gw_mAs = np.zeros(len(g))
        self.inflight = []                  # (gw index, t0, t1, rssi)
        self.recent = deque()               # finished beacons kept for overlap tests
        self.heard = {}                     # radio id -> rssi since the last report
        self.last_rssi = np.full(len(g), np.nan)
        self.last_heard_t = np.full(len(g), -1e9)
        self.busy = deque()                 # (t0, t1) the tag's radio is not on 433.0

        self.mode = 0                       # 0 outdoor, 1 indoor (set by commands)
        self.uwb_on_t = None
        self.next_report = 0.2
        self.next_rx = 0.2
        self.next_round = 0.0
        self.rounds = []                    # (t, {short: range}, truth x, y, indoor)
        self.pending = []                   # (t_deliver, kind, payload)
        self.anchors = {a.short: Anchor(a) for a in site.anchors}
        self.tag_mAs = self.sink_mAs = 0.0

        # metrics
        self.m = defaultdict(float)
        self.err_lora, self.err_lora_f, self.err_uwb, self.err_uwb_f = [], [], [], []
        self.series = []                    # (t, infra_mA, tag_mA, awake)
        self.io_conf = np.zeros((2, 2))     # truth x decision
        self.last_uwb_t = -1e9
        self.last_fix_truth = None          # (fix, truth x, truth y) at the fix time
        self.finished = False

    # ------------------------------------------------------------ helpers
    @property
    def truth_indoor(self):
        return self.site.inside(*self.pos)

    def truth_cell(self):
        return self.site.indoor_cell_at(*self.pos)

    def _busy_overlap(self, t0, t1):
        return any(a < t1 and b > t0 for a, b in self.busy)

    def _move(self, dt):
        if not self.manual:
            self.pos = self.path.step(dt).copy()
            if self.path.done:
                self.finished = True
            return
        new = self.pos + self.manual_v * dt
        s = self.site
        new = np.clip(new, 0.5, s.yard - 0.5)
        was, now = s.inside(*self.pos, strict=False), s.inside(*new, strict=False)
        if was != now:
            # only the doorway lets you through the envelope
            dx, dy = s.door
            crossing_y = abs(new[1] - dy) < 0.6 or abs(self.pos[1] - dy) < 0.6
            if not (crossing_y and abs(new[0] - dx) < 0.8):
                return
        self.pos = new

    # ------------------------------------------------------------ one step
    def step(self):
        t = self.t = self.t + DT
        self._move(DT)
        if not self.trail or np.hypot(*(self.pos - self.trail[-1])) > 0.25:
            self.trail.append(self.pos.copy())
        while self.busy and self.busy[0][1] < t - 0.2:
            self.busy.popleft()

        self._beacons(t)
        self._deliveries(t)
        if self.mode == 1 and t >= self.next_round:
            self.next_round = t + 1.0 / C.UWB_RATE_HZ
            self._ranging(t)
        if t >= self.next_report:
            self._report(t)
        self._anchor_timers(t)
        self._energy(DT)

    # ------------------------------------------------------------ beacons
    def _beacons(self, t):
        for i in range(len(self.gw_next)):
            if t >= self.gw_next[i]:
                self.gw_next[i] += self.gw_period[i]
                m = self.radio.mean(*self.pos)[i]
                r = m + self.rng.normal(0, C.MEAS_DB) + self.rng.normal(0, self.mis)
                self.inflight.append((i, t, t + C.AIRTIME_S, float(np.round(r))))
                self.m["beacons_sent"] += 1
        done = [b for b in self.inflight if b[2] <= t]
        if not done:
            return
        self.inflight = [b for b in self.inflight if b[2] > t]
        for b in done:
            self.recent.append(b)
        while self.recent and self.recent[0][2] < t - 0.1:
            self.recent.popleft()
        for i, t0, t1, r in done:
            if r < C.SENSITIVITY_DBM:
                self.m["lost_range"] += 1
                continue
            if self._busy_overlap(t0, t1):
                self.m["lost_deaf"] += 1
                continue
            hit = False
            for j, u0, u1, q in list(self.recent) + self.inflight:
                if j != i and u0 < t1 and u1 > t0 and q > r - C.CAPTURE_DB:
                    hit = True
                    break
            if hit:
                self.m["lost_collision"] += 1
                continue
            gid = self.site.gateways[i].id
            self.heard[gid] = int(r)
            self.last_rssi[i], self.last_heard_t[i] = r, t
            self.m["beacons_heard"] += 1

    # ------------------------------------------------------------ the tag
    def _report(self, t):
        period = C.REPORT_PERIOD_IN_S if self.mode == 1 else C.REPORT_PERIOD_OUT_S
        self.next_report = t + period
        rx = t >= self.next_rx
        rounds = self.rounds[-C.UWB_ROUNDS_PER_REPORT:]
        n_rng = sum(len(r[1]) for r in rounds)
        t1 = t + C.REPORT_BASE_S + C.REPORT_PER_RANGE_S * n_rng
        self.busy.append((t, t1))
        if rx:
            self.next_rx = t + C.CMD_PERIOD_S - 0.005
            self.busy.append((t1, t1 + C.CMD_WINDOW_S))
        rep = dict(tag=1, rx=rx, gw=dict(self.heard),
                   rounds=[(rt - t1, {"0x%04X" % k: v for k, v in rr.items()})
                           for rt, rr, *_ in rounds])
        truth = {round(rt - t1, 4): (x, y, ind) for rt, _, x, y, ind in rounds}
        self.heard, self.rounds = {}, []
        self.pending.append((t1, "report", (rep, truth)))
        self.m["reports"] += 1

    def _deliveries(self, t):
        due = [p for p in self.pending if p[0] <= t]
        if not due:
            return
        self.pending = [p for p in self.pending if p[0] > t]
        for t_d, kind, payload in due:
            if kind == "report":
                self._server(*payload, t_d)
            elif kind == "command":
                self._command_arrives(payload, t_d)

    def _server(self, rep, truth, t):
        out = self.brain.on_report(rep, t)
        truth_in = self.truth_indoor
        dec_in = self.brain.fsm in ("ENTERING", "INDOOR", "LEAVING")
        z = self.brain.zone
        tc = self.truth_cell()
        if truth_in and tc and z and dec_in:
            self.m["zone_n"] += 1
            self.m["zone_top1"] += z["top"][0][0] == "Z%d" % tc
            self.m["zone_top2"] += "Z%d" % tc in (z["top"][0][0], z["top"][1][0])
            self.m["awake_has_truth"] += tc in self.brain.awake
        f = out["lora_fix"]
        if f and not truth_in:
            e = math.hypot(f["x"] - self.pos[0], f["y"] - self.pos[1])
            self.err_lora.append(e)
            self.err_lora_f.append(math.hypot(f["xf"] - self.pos[0], f["yf"] - self.pos[1]))
            self.m["yard_n"] += 1
            self.m["yard_ok"] += f["key"] == "Y%d" % self.site.yard_cell_at(*self.pos)
        fixed = {round(f["t"] - t, 4): f for f in out["uwb_fixes"]}
        for dt, (x, y, ind) in truth.items():
            f = fixed.get(dt)
            deep = ind and self.site.envelope_depth(x, y) > 2.0
            if deep:
                self.m["service_n"] += 1
                self.m["service_ok"] += f is not None
            if f is not None:
                self.last_uwb_t = f["t"]
                self.last_fix_truth = (f, x, y)
                self.m["uwb_fixes"] += 1
                if ind:
                    self.err_uwb.append(math.hypot(f["x"] - x, f["y"] - y))
                    self.err_uwb_f.append(math.hypot(f["xf"] - x, f["yf"] - y))
        if out["cmd"] is not None:
            # the server answers within a few ms; the sink transmits at once
            self.pending.append((t + 0.005 + C.WAKE_AIRTIME_S, "command", out["cmd"]))
            self.m["commands"] += 1

    def _command_arrives(self, cmd, t):
        self.mode = cmd["mode"]
        if self.mode == 1 and self.uwb_on_t is None:
            self.uwb_on_t = t + C.UWB_START_S
        if self.mode == 0:
            self.uwb_on_t = None
        wanted = set(cmd["cells"])
        for sh, an in self.anchors.items():
            a = an.a
            if a.role == "A":
                if self.rng.random() > CAD_HIT:
                    continue                      # this one missed the preamble
                an.last_cmd = t
                if a.cell in wanted:
                    if an.state == "sleep":
                        an.state, an.ready_t = "waking", t + C.UWB_START_S
                        b = self.anchors[0x0B00 + a.cell]
                        b.state, b.ready_t = "waking", t + C.PARTNER_BOOT_S + C.UWB_START_S
                        b.last_cmd = t
                        self.m["wakeups"] += 1
                    else:
                        self.anchors[0x0B00 + a.cell].last_cmd = t
                else:
                    if an.state != "sleep":
                        an.state = "sleep"
                        self.anchors[0x0B00 + a.cell].state = "sleep"

    def _anchor_timers(self, t):
        for an in self.anchors.values():
            if an.state == "waking" and t >= an.ready_t:
                an.state = "ranging"
            if an.state != "sleep" and an.a.role == "A" and t - an.last_cmd > C.SAFETY_SLEEP_S:
                an.state = "sleep"
                self.anchors[0x0B00 + an.a.cell].state = "sleep"
                self.brain.log(t, "safety: A%d slept after %.0f s of silence"
                               % (an.a.cell, C.SAFETY_SLEEP_S))

    # ------------------------------------------------------------ UWB
    def _ranging(self, t):
        if self.uwb_on_t is None or t < self.uwb_on_t:
            return
        # one DS-TWR round with every awake anchor, ten times a second
        s = self.site
        got = {}
        tag_cell = s.indoor_cell_at(*self.pos)
        k = math.exp(-C.REPORT_PERIOD_IN_S / C.UWB_BIAS_TAU_S)
        for sh, an in self.anchors.items():
            if an.state != "ranging":
                continue
            a = an.a
            d = math.hypot(self.pos[0] - a.x, self.pos[1] - a.y)
            if d > C.UWB_MAX_RANGE_M or self.rng.random() < C.UWB_DROP:
                continue
            an.bias = k * an.bias + math.sqrt(1 - k * k) * self.rng.normal()
            sb = C.UWB_BIAS_BETA_CM / 100.0 * math.sqrt(d)
            r = d + sb * an.bias + self.rng.normal(0, C.UWB_WHITE_CM / 100.0)
            if tag_cell is None:
                r += 0.30 + abs(self.rng.normal(0, 0.10))       # through the envelope
            elif tag_cell != a.cell:
                r += 0.15 + abs(self.rng.normal(0, 0.08))       # through an inner wall
            got[sh] = round(r, 3)
        self.rounds.append((t, got, self.pos[0], self.pos[1], self.truth_indoor))

    # ------------------------------------------------------------ energy
    def node_current(self, role, state):
        return C.current(role, state, self.firmware)

    def _energy(self, dt):
        gw = self.node_current("gateway", "beacon_1hz")
        self.gw_mAs += gw * dt
        awake = 0
        for an in self.anchors.values():
            if an.a.role == "A":
                i = self.node_current("anchor_a", "cad_listen" if an.state == "sleep" else "ranging")
            else:
                i = self.node_current("anchor_b", "deep_sleep" if an.state == "sleep" else "ranging")
            an.mAs += i * dt
            awake += an.state != "sleep"
        tag = self.node_current("tag", "indoor" if self.mode == 1 else "outdoor")
        self.tag_mAs += tag * dt
        self.sink_mAs += self.node_current("sink", "rx") * dt
        self.m["awake_s"] += awake * dt
        if abs(self.site.envelope_depth(*self.pos)) > 2.0:
            dec = self.brain.fsm in ("ENTERING", "INDOOR", "LEAVING")
            self.io_conf[int(self.truth_indoor), int(dec)] += dt
        if self.mode == 1:
            self.m["indoor_s"] += dt
            self.m["awake_in_s"] += awake * dt
        if int(self.t / DT) % 10 == 0:
            self.series.append((self.t, self.infra_mA(), tag, awake))

    def infra_mA(self):
        s = 0.0
        for an in self.anchors.values():
            if an.a.role == "A":
                s += self.node_current("anchor_a", "cad_listen" if an.state == "sleep" else "ranging")
            else:
                s += self.node_current("anchor_b", "deep_sleep" if an.state == "sleep" else "ranging")
        return s + len(self.gw_mAs) * self.node_current("gateway", "beacon_1hz")

    def awake_count(self):
        return sum(an.state != "sleep" for an in self.anchors.values())

    # ------------------------------------------------------------ results
    def summary(self):
        T = max(self.t, 1e-9)

        def rmse(e):
            return float(np.sqrt(np.mean(np.square(e)))) if e else float("nan")

        def p95(e):
            return float(np.percentile(e, 95)) if e else float("nan")

        anchors_mAs = sum(an.mAs for an in self.anchors.values())
        infra_mAs = anchors_mAs + float(self.gw_mAs.sum())
        base = 32 * self.node_current("anchor_b", "rx_idle")
        io = self.io_conf
        m = self.m
        fixes = max(m["uwb_fixes"], 1)
        r = dict(
            sim_time_s=T,
            outdoor_rmse_m=rmse(self.err_lora),
            outdoor_rmse_filtered_m=rmse(self.err_lora_f),
            outdoor_cep95_m=p95(self.err_lora),
            yard_cell_correct_pct=100 * m["yard_ok"] / max(m["yard_n"], 1),
            indoor_rmse_cm=100 * rmse(self.err_uwb),
            indoor_rmse_filtered_cm=100 * rmse(self.err_uwb_f),
            indoor_cep95_cm=100 * p95(self.err_uwb_f),
            indoor_under_15cm_pct=100 * float(np.mean(np.array(self.err_uwb_f) < 0.15))
            if self.err_uwb_f else float("nan"),
            zone_top1_pct=100 * m["zone_top1"] / max(m["zone_n"], 1),
            zone_top2_pct=100 * m["zone_top2"] / max(m["zone_n"], 1),
            awake_set_has_truth_pct=100 * m["awake_has_truth"] / max(m["zone_n"], 1),
            service_pct=100 * m["service_ok"] / max(m["service_n"], 1),
            io_outdoor_correct_pct=100 * io[0, 0] / max(io[0].sum(), 1),
            io_indoor_correct_pct=100 * io[1, 1] / max(io[1].sum(), 1),
            beacons_heard_pct=100 * m["beacons_heard"] / max(m["beacons_sent"], 1),
            lost_collision_pct=100 * m["lost_collision"] / max(m["beacons_sent"], 1),
            lost_deaf_pct=100 * m["lost_deaf"] / max(m["beacons_sent"], 1),
            anchors_awake_mean_indoor=m["awake_in_s"] / max(m["indoor_s"], 1e-9),
            anchors_awake_mean_all=m["awake_s"] / T,
            escalations=self.brain.n_escalations,
            wakeups=int(m["wakeups"]),
            infra_mean_mA=infra_mAs / T,
            anchors_mean_mA=anchors_mAs / T,
            gateways_mean_mA=float(self.gw_mAs.sum()) / T,
            tag_mean_mA=self.tag_mAs / T,
            system_mean_mA=(infra_mAs + self.tag_mAs) / T,
            system_mAh_per_h=(infra_mAs + self.tag_mAs) / T,
            system_Wh_per_h=(infra_mAs + self.tag_mAs) / T * C.V_BATTERY / 1000.0,
            always_on_anchors_mA=base,
            anchor_saving_factor=base / max(anchors_mAs / T, 1e-9),
            energy_per_fix_mAs=(anchors_mAs + self.tag_mAs) / fixes,
            tag_battery_h=C.BATTERY_MAH / max(self.tag_mAs / T, 1e-9),
            firmware=self.firmware, rho=self.rho, policy=self.policy,
        )
        return r


if __name__ == "__main__":
    import time
    from core.site import Site
    from core.radiomap import simulated_survey
    s = Site()
    for *_, rm in simulated_survey(s):
        pass
    t0 = time.time()
    e = Engine(s, rm, rho=0.85)
    while not e.finished:
        e.step()
    print("simulated %.0f s in %.1f s" % (e.t, time.time() - t0))
    for k, v in e.summary().items():
        print("  %-28s %s" % (k, ("%.2f" % v) if isinstance(v, float) else v))
    print("events:")
    for t, text in list(e.brain.events)[:60]:
        print("  %7.2f  %s" % (t, text))
