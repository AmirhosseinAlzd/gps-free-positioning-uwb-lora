# -*- coding: utf-8 -*-
"""Hybrid LoRa + UWB positioning -- the graphical simulator of the thesis system.

Three steps, in order:

  1  SURVEY    walk the offline phase: forty packets in the centre of every one
               of the 16 building cells and 84 yard cells, plus the two door
               points. When it is done the radio map opens as a figure and is
               saved as an Excel workbook (and a PNG) in simulator/output/.
               "Load map" takes any workbook instead -- the thesis one, or a
               real survey written by the server.
  2  RUN       the tag walks round the yard, in through the door, through every
               cell and out again (or walk it yourself: tick Manual and use the
               arrow keys). Everything the real system does happens here:
               beacons, collisions, the tag's reports, the server's decisions,
               the wake list, anchors waking and sleeping, UWB ranging, the
               closed loop -- and every node's current.
  3  RESULTS   when the walk ends: the final accuracy, the energy per unit
               time, the time series, and the thesis's static benchmark on the
               same map for comparison. Saved as Excel and PNG.

    python app.py

Keys while running: arrows / WASD walk (Manual), Shift runs, Space pauses.
"""
import datetime
import math
import os
import sys
import tkinter as tk
from tkinter import filedialog, messagebox
from tkinter import font as tkfont

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import matplotlib                                              # noqa: E402
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure                            # noqa: E402

from core import config as C                                    # noqa: E402
from core.radiomap import RadioMap, simulated_survey            # noqa: E402
from core.site import Site                                      # noqa: E402
import benchmark                                                # noqa: E402
import engine as E                                              # noqa: E402

try:
    import ctypes
    ctypes.windll.shcore.SetProcessDpiAwareness(1)
except Exception:
    pass

OUT = os.path.join(HERE, "output")
os.makedirs(OUT, exist_ok=True)

FPS = 25
MAPW = 820
BG, PANEL_BG, INK, DIM = "#0f1720", "#141e29", "#e8eef5", "#8296a8"
YARD_C, BLDG_C, CELL_C, GRID_C = "#16212c", "#1b2836", "#22374a", "#1e2b38"
GREEN, RED, AMBER, BLUE, PURPLE, GREY = "#2fbf8f", "#e05a5a", "#e8a33d", "#5b9bd5", "#b07fe0", "#4a5866"
STATE_C = {"OUTDOOR": GREEN, "ENTERING": AMBER, "INDOOR": RED, "LEAVING": AMBER}


def rssi_colour(v, lo=-95.0, hi=-55.0):
    t = min(max((v - lo) / (hi - lo), 0.0), 1.0)
    r = int(40 + 215 * t)
    g = int(60 + 90 * (1 - abs(t - 0.5) * 2))
    b = int(150 * (1 - t) + 40)
    return "#%02x%02x%02x" % (r, g, b)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("LoRa + UWB hybrid positioning  —  thesis simulator v2")
        self.configure(bg=BG)
        self.mono = tkfont.Font(family="Consolas", size=9)
        self.mono_b = tkfont.Font(family="Consolas", size=9, weight="bold")
        self.head = tkfont.Font(family="Consolas", size=10, weight="bold")
        self.big = tkfont.Font(family="Consolas", size=15, weight="bold")

        self.site = Site()
        self.rmap = None
        self.eng = None
        self.phase = "idle"             # idle | survey | ready | run | done
        self.paused = False
        self.speed = 5
        self.survey_gen = None
        self.surveyor = None
        self.view = [-2.0, -2.0, 102.0, 102.0]
        self.keys = set()
        self.frame_no = 0
        self.last_summary = None

        self._build_toolbar()
        body = tk.Frame(self, bg=BG)
        body.pack(fill="both", expand=True)
        self.cv = tk.Canvas(body, width=MAPW, height=MAPW, bg=BG, highlightthickness=0)
        self.cv.pack(side="left", padx=(8, 4), pady=6)
        self.panel = tk.Frame(body, bg=PANEL_BG)
        self.panel.pack(side="left", fill="both", expand=True, padx=(4, 8), pady=6)
        self._build_panel()
        self.bind("<KeyPress>", self._key_down)
        self.bind("<KeyRelease>", self._key_up)
        self._set_phase("idle")
        self._after_id = self.after(int(1000 / FPS), self._tick)

    # ================================================================ widgets
    def _btn(self, parent, text, cmd, colour=BLUE):
        b = tk.Button(parent, text=text, command=cmd, bg="#1f2d3b", fg=INK,
                      activebackground=colour, activeforeground="#0b1016",
                      relief="flat", font=self.mono_b, padx=8, pady=3,
                      highlightthickness=1, highlightbackground=colour)
        b.pack(side="left", padx=3)
        return b

    def _build_toolbar(self):
        bar = tk.Frame(self, bg=BG)
        bar.pack(fill="x", padx=8, pady=(8, 0))
        tk.Label(bar, text="1", bg=AMBER, fg="#0b1016", font=self.head, width=2).pack(side="left")
        self.b_survey = self._btn(bar, "Survey radio map", self.start_survey, AMBER)
        self.b_show = self._btn(bar, "Show map", self.show_map, AMBER)
        self.b_load = self._btn(bar, "Load map…", self.load_map, AMBER)
        tk.Label(bar, text="  2", bg=BG, fg=INK, font=self.head).pack(side="left")
        tk.Label(bar, text="2", bg=GREEN, fg="#0b1016", font=self.head, width=2).pack(side="left")
        self.b_run = self._btn(bar, "Run", self.start_run, GREEN)
        self.b_pause = self._btn(bar, "Pause", self.toggle_pause, GREEN)
        self.b_reset = self._btn(bar, "Reset", self.reset_run, GREEN)
        tk.Label(bar, text="  speed", bg=BG, fg=DIM, font=self.mono).pack(side="left")
        self.speed_var = tk.IntVar(value=self.speed)
        for v in (1, 5, 20, 60):
            tk.Radiobutton(bar, text="%dx" % v, variable=self.speed_var, value=v,
                           command=lambda: setattr(self, "speed", self.speed_var.get()),
                           bg=BG, fg=INK, selectcolor="#1f2d3b", activebackground=BG,
                           font=self.mono).pack(side="left")
        tk.Label(bar, text="  3", bg=BG, fg=INK, font=self.head).pack(side="left")
        tk.Label(bar, text="3", bg=BLUE, fg="#0b1016", font=self.head, width=2).pack(side="left")
        self.b_results = self._btn(bar, "Results", self.show_results, BLUE)

        opt = tk.Frame(self, bg=BG)
        opt.pack(fill="x", padx=8, pady=(4, 0))
        tk.Label(opt, text="map age ρ", bg=BG, fg=DIM, font=self.mono).pack(side="left")
        self.rho_var = tk.DoubleVar(value=0.85)
        tk.Scale(opt, from_=1.0, to=0.6, resolution=0.05, orient="horizontal",
                 variable=self.rho_var, length=150, bg=BG, fg=INK, troughcolor="#1f2d3b",
                 highlightthickness=0, font=self.mono).pack(side="left")
        tk.Label(opt, text="  firmware", bg=BG, fg=DIM, font=self.mono).pack(side="left")
        self.fw_var = tk.StringVar(value="prod")
        for v, lab in (("prod", "production (CPU sleeps)"), ("test", "test (CPU awake)")):
            tk.Radiobutton(opt, text=lab, variable=self.fw_var, value=v, bg=BG, fg=INK,
                           selectcolor="#1f2d3b", activebackground=BG,
                           font=self.mono).pack(side="left")
        tk.Label(opt, text="  wake policy", bg=BG, fg=DIM, font=self.mono).pack(side="left")
        self.pol_var = tk.StringVar(value="lock")
        for v, lab in (("lock", "lock + hand-over"), ("strict", "strict (static study)")):
            tk.Radiobutton(opt, text=lab, variable=self.pol_var, value=v, bg=BG, fg=INK,
                           selectcolor="#1f2d3b", activebackground=BG,
                           font=self.mono).pack(side="left")
        self.manual_var = tk.BooleanVar(value=False)
        tk.Checkbutton(opt, text="Manual walk (arrows)", variable=self.manual_var, bg=BG,
                       fg=INK, selectcolor="#1f2d3b", activebackground=BG,
                       font=self.mono).pack(side="left", padx=10)

    def _section(self, title, colour=INK):
        f = tk.Frame(self.panel, bg=PANEL_BG)
        f.pack(fill="x", padx=8, pady=(6, 0))
        tk.Label(f, text=title, bg=PANEL_BG, fg=colour, font=self.head,
                 anchor="w").pack(fill="x")
        return f

    def _build_panel(self):
        top = tk.Frame(self.panel, bg=PANEL_BG)
        top.pack(fill="x", padx=8, pady=(6, 0))
        self.state_lbl = tk.Label(top, text="—", bg=PANEL_BG, fg=GREEN, font=self.big,
                                  anchor="w")
        self.state_lbl.pack(side="left")
        self.time_lbl = tk.Label(top, text="", bg=PANEL_BG, fg=DIM, font=self.mono,
                                 anchor="e")
        self.time_lbl.pack(side="right")
        self.phase_lbl = tk.Label(self.panel, text="", bg=PANEL_BG, fg=AMBER,
                                  font=self.mono_b, anchor="w", justify="left")
        self.phase_lbl.pack(fill="x", padx=8)

        f = self._section("indoors or outdoors?  (method A + method B, fused)")
        self.io_cv = tk.Canvas(f, height=26, bg=PANEL_BG, highlightthickness=0)
        self.io_cv.pack(fill="x")
        self.io_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=INK, font=self.mono,
                               anchor="w", justify="left")
        self.io_lbl.pack(fill="x")

        f = self._section("cell decision and wake list")
        self.zone_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=INK, font=self.mono,
                                 anchor="w", justify="left")
        self.zone_lbl.pack(fill="x")

        f = self._section("received power at the tag  (433.0 MHz beacons)")
        self.rssi_cv = tk.Canvas(f, height=14 * 15 + 4, bg=PANEL_BG, highlightthickness=0)
        self.rssi_cv.pack(fill="x")
        self.beacon_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=DIM, font=self.mono, anchor="w")
        self.beacon_lbl.pack(fill="x")

        f = self._section("UWB")
        self.uwb_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=INK, font=self.mono,
                                anchor="w", justify="left")
        self.uwb_lbl.pack(fill="x")

        f = self._section("energy  (measured currents, battery side)", GREEN)
        self.en_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=INK, font=self.mono,
                               anchor="w", justify="left")
        self.en_lbl.pack(fill="x")

        f = self._section("accuracy so far", BLUE)
        self.acc_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=INK, font=self.mono,
                                anchor="w", justify="left")
        self.acc_lbl.pack(fill="x")

        f = self._section("server log")
        self.log_lbl = tk.Label(f, text="", bg=PANEL_BG, fg=DIM, font=self.mono,
                                anchor="nw", justify="left", height=9)
        self.log_lbl.pack(fill="x")

    def _set_phase(self, phase):
        self.phase = phase
        has_map = self.rmap is not None
        run = phase == "run"
        self.b_survey.config(state="normal" if phase in ("idle", "ready", "done") else "disabled")
        self.b_load.config(state="normal" if phase in ("idle", "ready", "done") else "disabled")
        self.b_show.config(state="normal" if has_map else "disabled")
        self.b_run.config(state="normal" if has_map and phase in ("ready", "done") else "disabled")
        self.b_pause.config(state="normal" if run else "disabled")
        self.b_reset.config(state="normal" if self.eng is not None else "disabled")
        self.b_results.config(state="normal" if self.eng is not None else "disabled")
        msg = {
            "idle": "Step 1: build the radio map — press  Survey radio map  (or load one).",
            "survey": "Surveying: 40 packets in every cell centre…",
            "ready": "Radio map ready (%s).  Step 2: press  Run." % (
                self.rmap.source if has_map else ""),
            "run": "Running.  The tag walks the yard, enters, visits every cell, leaves.",
            "done": "Walk finished.  Step 3: the results window is open (Results).",
        }[phase]
        self.phase_lbl.config(text=msg)

    # ================================================================ step 1
    def start_survey(self):
        self.eng = None
        self.rmap = None
        self.survey_gen = simulated_survey(self.site)
        self._set_phase("survey")

    def _survey_tick(self):
        per_frame = max(1, self.speed // 2)
        for _ in range(per_frame):
            try:
                done, total, cell, rm = next(self.survey_gen)
            except StopIteration:
                self.survey_gen = None
                self.surveyor = None
                self._survey_finished()
                return
            self.rmap = rm
            self.surveyor = (cell.cx, cell.cy)
            self.phase_lbl.config(text="Surveying %s   %d / %d cells   (40 packets each)"
                                  % (cell.key, done, total))

    def _survey_finished(self):
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        png = os.path.join(OUT, "radiomap_%s.png" % stamp)
        xlsx = os.path.join(OUT, "radiomap_%s.xlsx" % stamp)
        fig = self.rmap.figure()
        fig.savefig(png, dpi=150, bbox_inches="tight")
        self.rmap.save_excel(xlsx, figure_png=png)
        self.map_files = (xlsx, png)
        self._set_phase("ready")
        self.phase_lbl.config(text="Radio map ready: %d fingerprints.  Saved:\n  %s\n  %s"
                              "\nStep 2: press  Run." % (len(self.rmap), xlsx, png))
        self.show_map()

    def show_map(self):
        if self.rmap is None:
            return
        w = tk.Toplevel(self)
        w.title("Radio map — %s" % self.rmap.source)
        fig = Figure(figsize=(14, 6.6), dpi=90)
        self.rmap.figure(fig)
        cv = FigureCanvasTkAgg(fig, master=w)
        cv.draw()
        cv.get_tk_widget().pack(fill="both", expand=True)
        bar = tk.Frame(w)
        bar.pack(fill="x")

        def save():
            p = filedialog.asksaveasfilename(defaultextension=".xlsx",
                                             initialdir=OUT, filetypes=[("Excel", "*.xlsx")])
            if p:
                png = os.path.splitext(p)[0] + ".png"
                fig.savefig(png, dpi=150, bbox_inches="tight")
                self.rmap.save_excel(p, figure_png=png)
        tk.Button(bar, text="Save as Excel + PNG…", command=save).pack(side="left", padx=4, pady=4)
        tk.Button(bar, text="Open output folder", command=lambda: os.startfile(OUT)
                  ).pack(side="left", padx=4, pady=4)

    def load_map(self):
        p = filedialog.askopenfilename(initialdir=os.path.join(os.path.dirname(HERE), "data"),
                                       filetypes=[("Excel", "*.xlsx")])
        if not p:
            return
        try:
            self.rmap = RadioMap.load_excel(self.site, p)
        except Exception as ex:
            messagebox.showerror("Load map", str(ex))
            return
        if not self.rmap.has_cross_terms():
            messagebox.showinfo(
                "Load map",
                "This workbook has no cross terms (building gateways heard from the "
                "yard and vice versa), like the thesis workbook. Method B of the "
                "indoor/outdoor detector needs them, so only method A will run.")
        self.eng = None
        self._set_phase("ready")
        self.show_map()

    # ================================================================ step 2
    def start_run(self):
        self.eng = E.Engine(self.site, self.rmap, rho=self.rho_var.get(),
                            firmware=self.fw_var.get(), policy=self.pol_var.get(),
                            manual=self.manual_var.get())
        self.paused = False
        self._set_phase("run")

    def toggle_pause(self):
        self.paused = not self.paused
        self.b_pause.config(text="Resume" if self.paused else "Pause")

    def reset_run(self):
        self.eng = None
        self._set_phase("ready" if self.rmap is not None else "idle")

    def _key_down(self, ev):
        k = ev.keysym.lower()
        if k == "space":
            if self.phase == "run":
                self.toggle_pause()
            return
        self.keys.add(k)

    def _key_up(self, ev):
        self.keys.discard(ev.keysym.lower())

    def _manual_velocity(self):
        v = np.zeros(2)
        if self.keys & {"left", "a"}:
            v[0] -= 1
        if self.keys & {"right", "d"}:
            v[0] += 1
        if self.keys & {"up", "w"}:
            v[1] += 1
        if self.keys & {"down", "s"}:
            v[1] -= 1
        n = np.hypot(*v)
        if n:
            v = v / n * E.WALK * (2.0 if self.keys & {"shift_l", "shift_r"} else 1.0)
        return v

    def _run_tick(self):
        e = self.eng
        if e.manual:
            e.manual_v = self._manual_velocity()
        steps = int(round(self.speed / FPS / E.DT))
        for _ in range(steps):
            e.step()
            if e.finished:
                self._set_phase("done")
                self.show_results()
                return

    # ================================================================ drawing
    def _target_view(self):
        s = self.site
        if self.eng is not None and self.eng.brain.fsm in ("ENTERING", "INDOOR", "LEAVING"):
            p = 4.0
            return [s.bx0 - p, s.by0 - p, s.bx0 + s.bside + p, s.by0 + s.bside + p]
        return [-2.0, -2.0, s.yard + 2.0, s.yard + 2.0]

    def w2p(self, x, y):
        vx0, vy0, vx1, vy1 = self.view
        sc = MAPW / (vx1 - vx0)
        return (x - vx0) * sc, (vy1 - y) * sc

    def _scale(self):
        return MAPW / (self.view[2] - self.view[0])

    def _draw(self):
        cv = self.cv
        cv.delete("all")
        s = self.site
        sc = self._scale()
        tgt = self._target_view()
        self.view = [a + (b - a) * 0.15 for a, b in zip(self.view, tgt)]
        x0, y0 = self.w2p(0, 0)
        x1, y1 = self.w2p(s.yard, s.yard)
        cv.create_rectangle(x0, y1, x1, y0, fill=YARD_C, outline="#2a3a4a")
        e, rm = self.eng, self.rmap

        # yard cells, tinted by the surveyed map
        for c in s.yard_cells:
            a, b = self.w2p(c.x0, c.y0 + c.side)
            p, q = self.w2p(c.x0 + c.side, c.y0)
            fill = ""
            if rm is not None and c.key in rm.cells:
                v = rm.cells[c.key]["vec"][:8]
                if np.any(~np.isnan(v)):
                    fill = rssi_colour(float(np.nanmax(v)))
            cv.create_rectangle(a, b, p, q, outline=GRID_C, fill=fill,
                                stipple="gray25" if fill else "")
        # the building and its cells
        bx, by = self.w2p(s.bx0, s.by0 + s.bside)
        bx1, by1 = self.w2p(s.bx0 + s.bside, s.by0)
        cv.create_rectangle(bx, by, bx1, by1, fill=BLDG_C, outline="#607d8b", width=2)
        awake = set(e.brain.awake) if e else set()
        zone = e.brain.zone if e else None
        top1 = int(zone["top"][0][0][1:]) if zone else None
        top2 = int(zone["top"][1][0][1:]) if zone else None
        for c in s.indoor:
            a, b = self.w2p(c.x0, c.y0 + c.side)
            p, q = self.w2p(c.x0 + c.side, c.y0)
            fill = CELL_C
            if rm is not None and c.key in rm.cells and e is None:
                v = rm.cells[c.key]["vec"][8:]
                fill = rssi_colour(float(np.nanmax(v)))
            if c.num in awake:
                fill = "#4a2530"
            cv.create_rectangle(a, b, p, q, fill=fill, outline="#35506a")
            if sc > 12:
                cv.create_text(a + 4, b + 3, text=c.key, anchor="nw", fill=DIM, font=self.mono)
            if c.num == top1:
                cv.create_rectangle(a + 2, b + 2, p - 2, q - 2, outline=AMBER, width=2, dash=(4, 2))
            elif c.num == top2:
                cv.create_rectangle(a + 3, b + 3, p - 3, q - 3, outline="#a06a20", dash=(2, 3))
        # the door
        dx, dy = s.door
        a, b = self.w2p(dx - 0.8, dy)
        p, q = self.w2p(dx + 0.8, dy)
        cv.create_line(a, b, p, q, fill=YARD_C, width=4)
        cv.create_text((a + p) / 2, b + 9, text="door", fill=DIM, font=self.mono)

        # anchors
        r = max(2.5, 0.25 * sc)
        for an in (e.anchors.values() if e else []):
            a = an.a
            x, y = self.w2p(a.x, a.y)
            col = {"sleep": GREY, "waking": AMBER, "ranging": GREEN}[an.state]
            cv.create_rectangle(x - r, y - r, x + r, y + r, fill=col, outline="")
            if an.state == "ranging" and sc > 12:
                d = math.hypot(e.pos[0] - a.x, e.pos[1] - a.y) * sc
                cv.create_oval(x - d, y - d, x + d, y + d, outline="#245e4b", dash=(2, 4))
        if e is None:
            for a in s.anchors:
                x, y = self.w2p(a.x, a.y)
                cv.create_rectangle(x - r, y - r, x + r, y + r, fill=GREY, outline="")
        # gateways: green if heard in the last 2 s
        now = e.t if e else 0
        for i, g in enumerate(s.gateways):
            x, y = self.w2p(g.x, g.y)
            heard = e is not None and now - e.last_heard_t[i] < 2.0
            col = GREEN if heard else "#b0403f"
            k = 7
            cv.create_polygon(x, y - k, x - k, y + k * 0.7, x + k, y + k * 0.7, fill=col,
                              outline="white")
            right = x > MAPW - 40
            cv.create_text(x - 9 if right else x + 9, y - 8, text=g.name, fill=col,
                           font=self.mono_b, anchor="e" if right else "w")

        # surveyor
        if self.surveyor:
            x, y = self.w2p(*self.surveyor)
            cv.create_oval(x - 6, y - 6, x + 6, y + 6, outline=AMBER, width=2)
            cv.create_text(x, y - 14, text="surveying", fill=AMBER, font=self.mono)

        if e:
            pts = [self.w2p(*p) for p in e.trail]
            if len(pts) > 1:
                cv.create_line(*[c for p in pts for c in p], fill="#56687a", width=1)
            lf = e.brain.lora_fix
            if lf and e.brain.fsm in ("OUTDOOR", "LEAVING"):
                x, y = self.w2p(lf["x"], lf["y"])
                rr = 5.0 * sc
                cv.create_oval(x - rr, y - rr, x + rr, y + rr, outline=BLUE, dash=(3, 3))
                xf, yf = self.w2p(lf["xf"], lf["yf"])
                cv.create_line(xf - 6, yf, xf + 6, yf, fill=BLUE, width=2)
                cv.create_line(xf, yf - 6, xf, yf + 6, fill=BLUE, width=2)
            uf = e.brain.uwb_fix
            if uf and e.t - uf["t"] < 1.0 and e.brain.fsm != "OUTDOOR":
                x, y = self.w2p(uf["xf"], uf["yf"])
                cv.create_oval(x - 5, y - 5, x + 5, y + 5, fill=PURPLE, outline="white")
            x, y = self.w2p(*e.pos)
            cv.create_oval(x - 4, y - 4, x + 4, y + 4, fill="white", outline="")

        # legend
        items = [("white", "tag (truth)"), (BLUE, "LoRa fix + 5 m"), (PURPLE, "UWB fix"),
                 (GREEN, "anchor ranging"), (GREY, "anchor asleep"), (AMBER, "LoRa top-1")]
        cv.create_rectangle(4, 4, 4 + 3 * 150, 42, fill="#0b1219", outline="#2a3a4a")
        for k, (col, txt) in enumerate(items):
            x, y = 12 + (k % 3) * 150, 14 + (k // 3) * 16
            cv.create_rectangle(x, y - 5, x + 10, y + 5, fill=col, outline="")
            cv.create_text(x + 16, y, text=txt, fill=DIM, font=self.mono, anchor="w")

    def _panel_update(self):
        e = self.eng
        if e is None:
            self.state_lbl.config(text="—", fg=DIM)
            self.time_lbl.config(text="")
            for w in (self.io_lbl, self.zone_lbl, self.uwb_lbl, self.en_lbl, self.acc_lbl,
                      self.log_lbl, self.beacon_lbl):
                w.config(text="")
            self.io_cv.delete("all")
            self.rssi_cv.delete("all")
            return
        b = e.brain
        truth = "indoor Z%d" % e.truth_cell() if e.truth_indoor else "outdoor"
        self.state_lbl.config(text=b.fsm, fg=STATE_C.get(b.fsm, INK))
        self.time_lbl.config(text="t = %6.1f s   x%d   truth: %s" % (e.t, self.speed, truth))

        # indoor/outdoor bar
        cv = self.io_cv
        cv.delete("all")
        W = max(int(cv.winfo_width()), 600)
        lo, hi = b.thr - 25, b.thr + 25

        def px(v):
            return 10 + (min(max(v, lo), hi) - lo) / (hi - lo) * (W - 20)
        cv.create_rectangle(10, 8, W - 10, 20, fill="#1f2d3b", outline="")
        cv.create_rectangle(px(b.thr - C.IO_HYST_DB), 6, px(b.thr + C.IO_HYST_DB), 22,
                            fill="#3a3320", outline="")
        cv.create_line(px(b.thr), 3, px(b.thr), 25, fill=AMBER)
        if not math.isnan(b.D):
            cv.create_oval(px(b.D) - 5, 9, px(b.D) + 5, 19, fill=RED if b.io_a else GREEN,
                           outline="white")
        cv.create_text(12, 14, text="out", fill=GREEN, font=self.mono, anchor="w")
        cv.create_text(W - 12, 14, text="in", fill=RED, font=self.mono, anchor="e")
        io = lambda v: "INDOOR " if v else "outdoor"   # noqa: E731
        self.io_lbl.config(text=(
            "A  D = mean(I1..I6) - mean(G1..G8) = %6.1f dB   threshold %.1f ± %.0f dB  -> %s\n"
            "B  nearest of %d fingerprints (unified map)                        -> %s\n"
            "   fused -> %s        state machine: %s" % (
                b.D, b.thr, C.IO_HYST_DB, io(b.io_a), len(b.U_keys),
                io(b.io_b) if b.unified else "n/a    ", io(b.io_f), b.fsm)))

        z = b.zone
        if z and b.fsm != "OUTDOOR":
            tops = "   ".join("%s %.2f dB" % (k, d) for k, d in z["top"])
            zt = ("top cells   %s\nmargin      %.1f %%  (>= %.0f %% -> one cell, else two)\n"
                  % (tops, 100 * z["margin"], 100 * C.MARGIN_MIN))
        else:
            zt = "outdoors: nearest yard cell %s\n\n" % (b.lora_fix["key"] if b.lora_fix else "—")
        zt += ("wake list   %s   (in force since %.1f s)\n"
               "escalation  level %d    lock %s    escalations so far %d" % (
                   ", ".join("Z%d" % c for c in b.awake) or "empty",
                   max(e.t - b.awake_t, 0) if b.awake else 0, b.level,
                   "Z%d" % b.lock_cell if b.lock_cell else "—", b.n_escalations))
        self.zone_lbl.config(text=zt)

        # RSSI bars
        cv = self.rssi_cv
        cv.delete("all")
        W = max(int(cv.winfo_width()), 600)
        for i, g in enumerate(self.site.gateways):
            y = 2 + i * 15
            cv.create_text(4, y + 6, text=g.name, fill=INK, font=self.mono, anchor="w")
            cv.create_rectangle(34, y + 1, W - 110, y + 12, fill="#1b2733", outline="")
            v, age = e.last_rssi[i], e.t - e.last_heard_t[i]
            if not math.isnan(v) and age < 10:
                t = (v + 125) / 75.0
                col = rssi_colour(v) if age < 2.5 else "#39485a"
                cv.create_rectangle(34, y + 1, 34 + (W - 144) * max(min(t, 1), 0), y + 12,
                                    fill=col, outline="")
                cv.create_text(W - 104, y + 6, text="%4.0f dBm  %4.1f s" % (v, age),
                               fill=INK if age < 2.5 else DIM, font=self.mono, anchor="w")
            else:
                cv.create_text(W - 104, y + 6, text="not heard", fill=DIM, font=self.mono,
                               anchor="w")
        m = e.m
        sent = max(m["beacons_sent"], 1)
        self.beacon_lbl.config(text="beacons heard %.0f %%   lost: collision %.0f %%, tag "
                               "transmitting/listening %.0f %%, out of range %.0f %%" % (
                                   100 * m["beacons_heard"] / sent,
                                   100 * m["lost_collision"] / sent,
                                   100 * m["lost_deaf"] / sent, 100 * m["lost_range"] / sent))

        # UWB
        uf = b.uwb_fix
        ranging = [an for an in e.anchors.values() if an.state == "ranging"]
        rng = "  ".join("%s %.2f m" % (an.a.label, math.hypot(e.pos[0] - an.a.x, e.pos[1] - an.a.y))
                        for an in ranging[:6])
        lt = e.last_fix_truth
        if lt and e.t - lt[0]["t"] < 1.0:
            f, tx, ty = lt
            err = math.hypot(f["xf"] - tx, f["yf"] - ty) * 100
            ut = ("fix  (%.2f, %.2f) m in Z%d   error %.1f cm at fix time   by %s\n"
                  "     reported %.2f s after the fix (five rounds per report)\n" %
                  (f["xf"], f["yf"], f["cell"], err, f["how"], e.t - f["t"]))
        else:
            ut = "no fix  (UWB %s)\n" % ("on" if e.mode == 1 else "off: tag outdoors")
        self.uwb_lbl.config(text=ut + "anchors ranging: %s" % (rng or "none"))

        # energy
        T = max(e.t, 1e-9)
        fw = e.firmware
        nA = sum(1 for an in e.anchors.values() if an.a.role == "A" and an.state != "sleep")
        nB = sum(1 for an in e.anchors.values() if an.a.role == "B" and an.state != "sleep")
        iA_s, iA_r = C.current("anchor_a", "cad_listen", fw), C.current("anchor_a", "ranging", fw)
        iB_s, iB_r = C.current("anchor_b", "deep_sleep", fw), C.current("anchor_b", "ranging", fw)
        iG = C.current("gateway", "beacon_1hz", fw)
        iT = C.current("tag", "indoor" if e.mode else "outdoor", fw)
        nowA = nA * iA_r + (16 - nA) * iA_s
        nowB = nB * iB_r + (16 - nB) * iB_s
        anch = sum(an.mAs for an in e.anchors.values()) / T
        gw = float(e.gw_mAs.sum()) / T
        tag = e.tag_mAs / T
        base = 32 * C.current("anchor_b", "rx_idle", fw)
        self.en_lbl.config(text=(
            "node                 count   now (mA)   mean (mA)\n"
            "gateways (beacon)      14   %8.1f\n"
            "anchor A  %2d ranging  16   %8.1f\n"
            "anchor B  %2d ranging  16   %8.1f\n"
            "  all 32 anchors            %8.1f   %8.1f\n"
            "tag (%s)            1   %8.1f   %8.1f\n"
            "infrastructure total        %8.1f   %8.1f\n"
            "system (infra + tag)        %8.1f   %8.1f  = %.0f mAh/h = %.2f Wh/h\n"
            "anchors always on: %.0f mA  ->  %.1f x less     firmware: %s" % (
                14 * iG, nA, nowA, nB, nowB, nowA + nowB, anch,
                "in " if e.mode else "out", iT, tag, 14 * iG + nowA + nowB, gw + anch,
                14 * iG + nowA + nowB + iT, gw + anch + tag, gw + anch + tag,
                (gw + anch + tag) * C.V_BATTERY / 1000, base, base / max(anch, 1e-9), fw)))

        def rmse(v):
            return float(np.sqrt(np.mean(np.square(v)))) if v else float("nan")

        def fmt(v, f):
            return "   —" if isinstance(v, float) and math.isnan(v) else f % v
        self.acc_lbl.config(text=(
            "outdoor   RMSE %s m raw (cell centre)   %s m filtered   yard cell right %4.1f %%\n"
            "indoor    RMSE %s cm   under 15 cm %s %%   service %4.1f %%   fixes %d\n"
            "cell      top-1 %4.1f %%   top-2 %4.1f %%   true cell in wake list %4.1f %%\n"
            "in/out    outdoor right %4.1f %%   indoor right %4.1f %%   (beyond 2 m of the wall)" % (
                fmt(rmse(e.err_lora), "%5.2f"), fmt(rmse(e.err_lora_f), "%5.2f"),
                100 * m["yard_ok"] / max(m["yard_n"], 1),
                fmt(100 * rmse(e.err_uwb_f), "%5.1f"),
                fmt(100 * float(np.mean(np.array(e.err_uwb_f) < 0.15))
                    if e.err_uwb_f else float("nan"), "%4.1f"),
                100 * m["service_ok"] / max(m["service_n"], 1), int(m["uwb_fixes"]),
                100 * m["zone_top1"] / max(m["zone_n"], 1), 100 * m["zone_top2"] / max(m["zone_n"], 1),
                100 * m["awake_has_truth"] / max(m["zone_n"], 1),
                100 * e.io_conf[0, 0] / max(e.io_conf[0].sum(), 1e-9),
                100 * e.io_conf[1, 1] / max(e.io_conf[1].sum(), 1e-9))))
        self.log_lbl.config(text="\n".join("%7.2f  %s" % ev for ev in list(b.events)[-9:]))

    # ================================================================ step 3
    def show_results(self):
        e = self.eng
        if e is None:
            return
        r = e.summary()
        bench = benchmark.run(self.site, self.rmap, rhos=(1.0, e.rho))
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        w = tk.Toplevel(self)
        w.title("Results — %.0f s simulated" % e.t)
        w.configure(bg=BG)
        fig = Figure(figsize=(13.5, 7.8), dpi=88)
        ax1, ax2 = fig.add_subplot(2, 3, 1), fig.add_subplot(2, 3, 2)
        ax3, ax4 = fig.add_subplot(2, 3, 3), fig.add_subplot(2, 1, 2)
        for ax, errs, unit, lab in ((ax1, e.err_lora_f, 1.0, "outdoor (LoRa, filtered)"),
                                    (ax2, e.err_uwb_f, 100.0, "indoor (UWB, filtered)")):
            if errs:
                v = np.sort(np.array(errs) * unit)
                ax.plot(v, np.arange(1, len(v) + 1) / len(v), lw=2)
            ax.set_title("error CDF, " + lab, fontsize=9)
            ax.set_xlabel("error (%s)" % ("m" if unit == 1 else "cm"))
            ax.grid(alpha=0.3)
        ax2.axvline(15, color="red", ls="--", lw=1)
        T = e.t
        parts = [("gateways", r["gateways_mean_mA"]), ("anchors", r["anchors_mean_mA"]),
                 ("tag", r["tag_mean_mA"])]
        ax3.bar([p[0] for p in parts], [p[1] for p in parts],
                color=["#5b9bd5", "#2fbf8f", "#e8a33d"])
        for i, p in enumerate(parts):
            ax3.text(i, p[1], "%.0f" % p[1], ha="center", va="bottom", fontsize=9)
        ax3.set_title("mean current by node group (mA)", fontsize=9)
        if e.series:
            s = np.array(e.series)
            ax4.plot(s[:, 0], s[:, 1], label="infrastructure (mA)", lw=1.4)
            ax4.plot(s[:, 0], s[:, 2], label="tag (mA)", lw=1.2)
            ax5 = ax4.twinx()
            ax5.plot(s[:, 0], s[:, 3], color="#b07fe0", lw=1.0, label="anchors awake")
            ax5.set_ylabel("anchors awake")
            ax4.set_xlabel("time (s)")
            ax4.set_ylabel("current (mA)")
            ax4.legend(loc="upper left", fontsize=8)
            ax5.legend(loc="upper right", fontsize=8)
        ax4.set_title("current over the walk (the step is the door)", fontsize=9)
        fig.tight_layout()
        png = os.path.join(OUT, "results_%s.png" % stamp)
        fig.savefig(png, dpi=130)
        cv = FigureCanvasTkAgg(fig, master=w)
        cv.draw()
        cv.get_tk_widget().pack(side="left", fill="both", expand=True)

        b0, b1 = bench[0], bench[-1]
        text = (
            "FINAL RESULTS   (%.0f s, map age rho %.2f, %s firmware, %s policy)\n\n"
            "ACCURACY\n"
            "  outdoor   %.2f m RMSE filtered   (%.2f m raw cell centre, CEP95 %.1f m)\n"
            "  indoor    %.1f cm RMSE filtered  (under 15 cm: %.0f %%, CEP95 %.0f cm)\n"
            "  service   %.1f %% of indoor ranging rounds gave a fix\n"
            "  cell      top-1 %.1f %%, top-2 %.1f %%, true cell woken %.1f %%\n"
            "  in / out  %.1f %% outdoor, %.1f %% indoor right\n\n"
            "ENERGY PER UNIT TIME\n"
            "  anchors (32)        %7.1f mA   (always on: %.0f mA, %.1f x)\n"
            "  gateways (14)       %7.1f mA\n"
            "  tag                 %7.1f mA   battery %.0f h\n"
            "  system              %7.1f mA = %.0f mAh per hour = %.2f Wh per hour\n"
            "  per delivered fix   %7.1f mA.s\n"
            "  anchors awake       %.2f indoors, %.2f overall\n\n"
            "THESIS STATIC BENCHMARK ON THIS MAP (section 4-11)\n"
            "  rho %.2f  indoor RMSE %.2f m, top-1 %.1f %%, top-2 %.1f %%\n"
            "            outdoor RMSE %.2f m\n"
            "  rho %.2f  indoor RMSE %.2f m, top-1 %.1f %%, top-2 %.1f %%\n"
            "            outdoor RMSE %.2f m\n\n"
            "The walk and the benchmark measure different things: the\n"
            "benchmark stands still and averages five packets; the walk\n"
            "moves at 1.4 m/s and loses packets to collisions and to the\n"
            "tag's own transmissions.\n\nsaved:\n  %s\n  %s" % (
                T, e.rho, e.firmware, e.policy,
                r["outdoor_rmse_filtered_m"], r["outdoor_rmse_m"], r["outdoor_cep95_m"],
                r["indoor_rmse_filtered_cm"], r["indoor_under_15cm_pct"], r["indoor_cep95_cm"],
                r["service_pct"], r["zone_top1_pct"], r["zone_top2_pct"],
                r["awake_set_has_truth_pct"], r["io_outdoor_correct_pct"],
                r["io_indoor_correct_pct"],
                r["anchors_mean_mA"], r["always_on_anchors_mA"], r["anchor_saving_factor"],
                r["gateways_mean_mA"], r["tag_mean_mA"], r["tag_battery_h"],
                r["system_mean_mA"], r["system_mAh_per_h"], r["system_Wh_per_h"],
                r["energy_per_fix_mAs"], r["anchors_awake_mean_indoor"],
                r["anchors_awake_mean_all"],
                b0["rho"], b0["indoor"]["rmse"], b0["indoor"]["top1"], b0["indoor"]["top2"],
                b0["outdoor"]["rmse"],
                b1["rho"], b1["indoor"]["rmse"], b1["indoor"]["top1"], b1["indoor"]["top2"],
                b1["outdoor"]["rmse"], png, os.path.join(OUT, "results_%s.xlsx" % stamp)))
        tk.Label(w, text=text, bg=BG, fg=INK, font=self.mono, justify="left",
                 anchor="nw").pack(side="left", fill="y", padx=10, pady=10)
        self._save_results_xlsx(os.path.join(OUT, "results_%s.xlsx" % stamp), r, bench, png)
        self.last_summary = r

    def _save_results_xlsx(self, path, r, bench, png):
        from openpyxl import Workbook
        from openpyxl.drawing.image import Image as XLImage
        e = self.eng
        wb = Workbook()
        ws = wb.active
        ws.title = "Summary"
        ws.append(["metric", "value"])
        for k, v in r.items():
            ws.append([k, float(v) if isinstance(v, (int, float, np.floating)) else str(v)])
        ws.column_dimensions["A"].width = 34
        ws = wb.create_sheet("Benchmark")
        ws.append(["rho", "indoor RMSE (m)", "indoor top-1 %", "indoor top-2 %",
                   "indoor top-3 %", "outdoor RMSE (m)", "outdoor top-1 %"])
        for b in bench:
            ws.append([b["rho"], b["indoor"]["rmse"], b["indoor"]["top1"], b["indoor"]["top2"],
                       b["indoor"]["top3"], b["outdoor"]["rmse"], b["outdoor"]["top1"]])
        ws = wb.create_sheet("Energy_per_node")
        ws.append(["node", "role", "cell", "mean current (mA)", "charge (mAh)"])
        T = max(e.t, 1e-9)
        for i, g in enumerate(self.site.gateways):
            ws.append([g.name, "gateway", "", e.gw_mAs[i] / T, e.gw_mAs[i] / 3600])
        for an in e.anchors.values():
            ws.append([an.a.label, "anchor " + an.a.role, an.a.cell, an.mAs / T, an.mAs / 3600])
        ws.append(["tag", "tag", "", e.tag_mAs / T, e.tag_mAs / 3600])
        ws = wb.create_sheet("Time_series")
        ws.append(["t (s)", "infrastructure (mA)", "tag (mA)", "anchors awake"])
        for row in e.series:
            ws.append(list(row))
        ws = wb.create_sheet("Errors")
        ws.append(["outdoor raw (m)", "outdoor filtered (m)", "indoor raw (cm)",
                   "indoor filtered (cm)"])
        n = max(len(e.err_lora), len(e.err_uwb))
        for k in range(n):
            ws.append([e.err_lora[k] if k < len(e.err_lora) else None,
                       e.err_lora_f[k] if k < len(e.err_lora_f) else None,
                       100 * e.err_uwb[k] if k < len(e.err_uwb) else None,
                       100 * e.err_uwb_f[k] if k < len(e.err_uwb_f) else None])
        ws = wb.create_sheet("Server_log")
        ws.append(["t (s)", "event"])
        for t, text in e.brain.events:
            ws.append([t, text])
        if os.path.exists(png):
            ws = wb.create_sheet("Figure")
            im = XLImage(png)
            im.width, im.height = int(im.width * 0.6), int(im.height * 0.6)
            ws.add_image(im, "A1")
        wb.save(path)

    # ================================================================ loop
    def _tick(self):
        try:
            if self.phase == "survey" and self.survey_gen is not None:
                self._survey_tick()
            elif self.phase == "run" and self.eng is not None and not self.paused:
                self._run_tick()
            self._draw()
            self.frame_no += 1
            if self.frame_no % 3 == 0:
                self._panel_update()
        except Exception as ex:                  # keep the window alive, show why
            import traceback
            traceback.print_exc()
            self.phase_lbl.config(text="error: %s" % ex)
            self.paused = True
        self._after_id = self.after(int(1000 / FPS), self._tick)

    def destroy(self):
        try:
            self.after_cancel(self._after_id)     # no tick into a closed window
        except Exception:
            pass
        super().destroy()


if __name__ == "__main__":
    app = App()
    if "--demo" in sys.argv:
        # a headless check: survey, run 60 s, grab the window, quit
        def demo():
            app.speed = 60
            app.start_survey()

            def wait_survey():
                if app.phase == "survey":
                    app.after(200, wait_survey)
                    return
                for w in app.winfo_children():
                    if isinstance(w, tk.Toplevel):
                        w.destroy()
                app.start_run()
                app.after(int(float(sys.argv[-1]) * 1000) if sys.argv[-1].replace(".", "").isdigit()
                          else 12000, grab)

            def grab():
                if app.phase == "run":                 # let the walk finish first
                    app.after(500, grab)
                    return
                try:
                    from PIL import ImageGrab
                    app.update()
                    x, y = app.winfo_rootx(), app.winfo_rooty()
                    w, h = app.winfo_width(), app.winfo_height()
                    ImageGrab.grab((x, y, x + w, y + h)).save(os.path.join(OUT, "demo_screen.png"))
                except Exception as ex:                # no desktop to capture: fine
                    print("screen capture unavailable:", ex)
                app.destroy()
            app.after(300, wait_survey)
        app.after(500, demo)
    app.mainloop()
