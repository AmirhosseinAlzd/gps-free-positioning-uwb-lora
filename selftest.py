# -*- coding: utf-8 -*-
"""One command that checks the whole v2 project still works and still agrees
with the thesis. Run it after any change.

    python selftest.py

Checks, in order:
  1  geometry, channel and positioning core (their own asserts)
  2  the simulated survey reproduces the thesis radio maps to the tenth of a dB
  3  the static benchmark reproduces the thesis indoor top-1 (83.9 % at rho 1)
  4  a full simulated walk: every headline number inside a sane band
  5  the real server, through the software sink, agrees with the simulator
"""
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "simulator"))

ok = True


def check(name, cond, detail=""):
    global ok
    print("  %s  %s %s" % ("PASS" if cond else "FAIL", name, detail))
    ok = ok and cond


def main():
    print("1  modules")
    for mod in ("core.site", "core.channel", "core.positioning"):
        r = subprocess.run([sys.executable, "-m", mod], cwd=HERE, capture_output=True, text=True)
        check(mod, r.returncode == 0, r.stdout.strip().splitlines()[-1] if r.stdout else r.stderr[-200:])

    from core.site import Site
    from core.radiomap import simulated_survey
    s = Site()
    for *_, rm in simulated_survey(s):
        pass

    print("2  survey against the thesis tables")
    thesis = os.path.join(HERE, "data", "radiomap_thesis.xlsx")
    from core.radiomap import RadioMap
    th = RadioMap.load_excel(s, thesis)
    bi = [i for i, g in enumerate(s.gateways) if g.where == "building"]
    yi = [i for i, g in enumerate(s.gateways) if g.where == "yard"]
    bad = 0
    for k, c in th.cells.items():
        cols = bi if c["kind"] == "indoor" else yi
        a = [round(float(v), 1) for v in rm.cells[k]["vec"][cols]]
        b = [round(float(v), 1) for v in c["vec"][cols]]
        bad += a != b
    check("simulated survey == thesis workbook", bad == 0, "(%d cells differ)" % bad)

    print("3  static benchmark")
    import benchmark
    b = benchmark.run(s, rm, rhos=(1.0,))[0]
    check("indoor top-1 at rho 1.0 = 83.9 %", abs(b["indoor"]["top1"] - 83.9) < 0.05,
          "(%.1f %%)" % b["indoor"]["top1"])

    print("4  simulated walk")
    import engine as E
    e = E.Engine(s, rm, rho=0.85)
    while not e.finished:
        e.step()
    r = e.summary()
    check("indoor UWB RMSE under 20 cm", r["indoor_rmse_filtered_cm"] < 20,
          "(%.1f cm)" % r["indoor_rmse_filtered_cm"])
    check("true cell always in the wake list", r["awake_set_has_truth_pct"] > 99,
          "(%.1f %%)" % r["awake_set_has_truth_pct"])
    check("service above 90 %", r["service_pct"] > 90, "(%.1f %%)" % r["service_pct"])
    check("indoor/outdoor right above 95 %", min(r["io_outdoor_correct_pct"],
                                                 r["io_indoor_correct_pct"]) > 95,
          "(%.1f / %.1f %%)" % (r["io_outdoor_correct_pct"], r["io_indoor_correct_pct"]))
    check("outdoor RMSE under 12 m", r["outdoor_rmse_filtered_m"] < 12,
          "(%.2f m)" % r["outdoor_rmse_filtered_m"])
    check("anchors at least 10 x below always-on", r["anchor_saving_factor"] > 10,
          "(%.1f x)" % r["anchor_saving_factor"])

    print("5  real server through the software sink")
    import tempfile
    tmp = tempfile.mkdtemp()
    mp = os.path.join(tmp, "map.xlsx")
    rm.save_excel(mp)
    srv = os.path.join(HERE, "server", "server.py")
    logs = os.path.join(HERE, "server", "logs")
    before = set(os.listdir(logs)) if os.path.isdir(logs) else set()
    subprocess.run([sys.executable, srv, "run", "--port", "SIM", "--map", mp],
                   capture_output=True, text=True, timeout=900)
    new = sorted(set(os.listdir(logs)) - before)
    fx = [f for f in new if f.startswith("fixes_")]
    if not fx:
        check("server produced a log", False)
    else:
        import csv
        uw = []
        for row in csv.DictReader(open(os.path.join(logs, fx[-1]))):
            if row["kind"] == "uwb" and row["truth_x"]:
                uw.append(math.hypot(float(row["x_filt_m"]) - float(row["truth_x"]),
                                     float(row["y_filt_m"]) - float(row["truth_y"])))
        rmse = 100 * math.sqrt(sum(x * x for x in uw) / max(len(uw), 1))
        check("server UWB RMSE under 20 cm", rmse < 20, "(%.1f cm over %d fixes)" % (rmse, len(uw)))
    for f in new:                                 # a test leaves no litter
        os.remove(os.path.join(logs, f))

    print("\nALL PASS" if ok else "\nSOMETHING FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
