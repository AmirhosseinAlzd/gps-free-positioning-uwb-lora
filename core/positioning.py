# -*- coding: utf-8 -*-
"""The server's decision logic -- one implementation, run by both the simulator
and the real server, so that what the simulator shows is what the system does.

Per tag report (thesis figure 3-2, steps 5 to 18):

  1. average each gateway over the last RSSI_WINDOW_S seconds
  2. indoors or outdoors?  method A (difference of means, hysteresis) and
     method B (nearest cell of the unified map), fused; a state machine with
     two intermediate states keeps the decision from chattering
  3. outdoors: nearest of the yard fingerprints -> a cell label and its centre,
     smoothed by the constant-velocity filter
  4. indoors : nearest of the sixteen building fingerprints -> top cells and the
     confidence margin -> the wake set (one cell, or two below 5 % margin)
  5. the complete awake list goes out in the tag's next downlink window; an
     anchor not on it sleeps at once
  6. closed loop: with the ranges back, test every hypothesis; a range longer
     than the cell diagonal, a missing pair, or a solution outside the woken
     cells proves the set wrong and escalates it (third candidate, then the
     neighbourhood)
  7. two anchors: the closed form, the cell label picking the root (Theorem 3-1);
     three or more: weighted least squares (ALGO 3-1, line 9); then the
     constant-velocity Kalman filter

Three rules the static study of section 4-11 could not express, because they
concern a tag that moves:

  lock      once a fix is geometrically consistent the cell it lies in is proven;
            the next wake list follows the fix -- plus the neighbour it is about
            to enter, near an edge -- instead of being re-guessed from LoRa
  mirror    two anchors cannot tell a tag in their cell from its reflection in
            the anchor wall; a tag that walks out through that wall is followed
            by the root that continues its track, not by Theorem 3-1's root
  door      a tag that has just come in is behind a door; the door cell is woken
            together with LoRa's guess until the first fix
Policy "strict" disables the lock, which reproduces the static study's rule.
"""
import math
from collections import deque

import numpy as np

from . import config as C

HANDOVER_S = 1.5        # lock: pre-wake a neighbour the tag will reach this soon
HANDOVER_MIN_M = 0.8    # ...and any neighbour closer than this, whatever the heading
LOCK_HOLD_S = 1.0       # a fix older than this no longer holds the lock
TRACK_HOLD_S = 0.6      # the filter's prediction is trusted for this long
LS_RESID_M = 0.40       # a least-squares fix with a larger RMS residual is rejected
OUT_KNN = 4             # outdoor position: weighted mean of this many nearest cells
MIRROR_STRIP_M = 2.0    # closer than this to its own anchor wall, a tag could be
                        # its own reflection: the cell beyond that wall stays awake


def rms_distance(obs, fps, min_common=3):
    """Distance over the gateways both vectors know, normalised by their count
    (thesis 3-3-3): a missing gateway neither helps nor hurts a cell."""
    ok = ~np.isnan(obs)[None, :] & ~np.isnan(fps)
    diff = np.where(ok, fps - np.where(np.isnan(obs), 0.0, obs)[None, :], 0.0)
    cnt = ok.sum(axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        d = np.sqrt((diff ** 2).sum(axis=1) / np.maximum(cnt, 1))
    d[cnt < min_common] = np.inf
    return d


def sigma_range_m(r):
    """sigma(d) of 4-10-2, square-root model, in metres."""
    return math.sqrt((C.UWB_WHITE_CM / 100.0) ** 2 +
                     (C.UWB_BIAS_BETA_CM / 100.0 * math.sqrt(max(r, 0.0))) ** 2)


def pair_roots(a, b, r1, r2):
    """Both roots of the two-anchor problem (3-4-3) and the unit normal of the
    anchor baseline. Returns (p_plus, p_minus, ey, local frame, degenerate)."""
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    L = math.hypot(bx - ax, by - ay)
    ex = np.array([(bx - ax) / L, (by - ay) / L])
    ey = np.array([-ex[1], ex[0]])
    u = (r1 * r1 - r2 * r2 + L * L) / (2 * L)
    h2 = r1 * r1 - u * u
    v = math.sqrt(max(h2, 0.0))
    base = np.array([ax, ay]) + u * ex
    return base + v * ey, base - v * ey, (ex, ey, L, u, v), h2 < 0


def pair_cov(r1, r2, frame):
    ex, ey, L, u, v = frame
    vv = max(v, 0.3)
    G = np.array([[r1 / L, -r2 / L],
                  [r1 * (1 - u / L) / vv, u * r2 / (L * vv)]])
    S = np.diag([sigma_range_m(r1) ** 2, sigma_range_m(r2) ** 2])
    Rot = np.column_stack([ex, ey])
    return Rot @ (G @ S @ G.T) @ Rot.T


def solve_pair(a, b, r1, r2, toward):
    """Closed form with Theorem 3-1: keep the root on the side of `toward`."""
    pp, pm, fr, deg = pair_roots(a, b, r1, r2)
    ey = fr[1]
    side = (toward[0] - a[0]) * ey[0] + (toward[1] - a[1]) * ey[1]
    p = pp if side >= 0 else pm
    return float(p[0]), float(p[1]), pair_cov(r1, r2, fr), deg


def solve_ls(anchors, ranges, x0, iters=10):
    """Weighted Gauss-Newton over three or more anchors. Returns (p, cov, rms)."""
    A = np.asarray(anchors, float)
    r = np.asarray(ranges, float)
    w = np.array([1.0 / sigma_range_m(x) ** 2 for x in r])
    p = np.asarray(x0, float).copy()
    for _ in range(iters):
        d = np.maximum(np.hypot(*(p - A).T), 1e-6)
        J = (p - A) / d[:, None]
        H = J.T @ (w[:, None] * J)
        g = J.T @ (w * (r - d))
        try:
            dp = np.linalg.solve(H + 1e-9 * np.eye(2), g)
        except np.linalg.LinAlgError:
            break
        p = p + dp
        if np.hypot(*dp) < 1e-4:
            break
    d = np.hypot(*(p - A).T)
    rms = float(np.sqrt(np.mean((r - d) ** 2)))
    try:
        cov = np.linalg.inv(J.T @ (w[:, None] * J))
    except np.linalg.LinAlgError:
        cov = np.eye(2)
    return p, cov, rms


class KalmanCV:
    """Constant-velocity filter (3-6). q is the acceleration spectral density."""

    def __init__(self, q=0.6):
        self.q, self.x, self.P, self.t = q, None, None, None
        self.rejected = 0

    def reset(self):
        self.x = None

    def predict(self, t):
        if self.x is None:
            return None
        dt = max(t - self.t, 0.0)
        return self.x[:2] + self.x[2:] * dt

    def update(self, t, z, R):
        z = np.asarray(z, float)
        # three outliers in a row mean the filter, not the measurements, is
        # wrong (it started on a bad fix): start again from the measurement
        if self.x is None or t - self.t > 2.0 or self.rejected >= 3:
            self.rejected = 0
            self.x = np.array([z[0], z[1], 0.0, 0.0])
            self.P = np.diag([R[0, 0], R[1, 1], 1.0, 1.0])
            self.t = t
            return self.x[:2].copy(), True
        dt = max(t - self.t, 1e-3)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        Qb = np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]]) * self.q
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = Qb
        Q[np.ix_([1, 3], [1, 3])] = Qb
        x = F @ self.x
        P = F @ self.P @ F.T + Q
        H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], float)
        S = H @ P @ H.T + R
        y = z - H @ x
        if float(y @ np.linalg.solve(S, y)) > 25.0:     # a 5-sigma outlier
            self.x, self.P, self.t = x, P, t
            self.rejected += 1
            return self.x[:2].copy(), False
        self.rejected = 0
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ y
        self.P = (np.eye(4) - K @ H) @ P
        self.t = t
        return self.x[:2].copy(), True


class Brain:
    def __init__(self, site, rmap, policy="lock", tag_id=1, auto_command=True):
        """auto_command: the simulator sends the wake list the moment a report
        opens the tag's window. The real server instead keeps the sink's cached
        list up to date (next_command) and is told when the sink transmitted it
        (command_sent) -- the same decisions, the timing the hardware has."""
        self.site, self.rm, self.policy, self.tag_id = site, rmap, policy, tag_id
        self.auto_command = auto_command
        g = site.gateways
        self.col = {gw.id: i for i, gw in enumerate(g)}
        self.yi = [i for i, gw in enumerate(g) if gw.where == "yard"]
        self.bi = [i for i, gw in enumerate(g) if gw.where == "building"]
        self.Z_keys, self.Z_fp = rmap.matrix("indoor", self.bi)
        self.Y_keys, self.Y_fp = rmap.matrix("yard", self.yi)
        self.U_keys, self.U_fp = rmap.matrix(None, None, refs=True)
        self.U_kind = [rmap.cells[k]["kind"] for k in self.U_keys]
        self.unified = rmap.has_cross_terms()
        self.thr = self._threshold()
        dx, dy = site.door
        behind = [c.num for c in site.indoor if c.contains(dx, dy, margin=0.5)]
        self.door_cells = sorted(set(behind) | {self._inward(n) for n in behind} - {None})
        self.buf = [deque() for _ in g]
        self.fsm, self.fsm_count = "OUTDOOR", 0
        self.io_a = self.io_b = self.io_f = 0
        self.D = float("nan")
        self.zone = None
        self.level, self.level_t = 0, -1e9
        self.awake, self.awake_t = [], -1e9
        self.want = []
        self.cmd_seq = 0
        self.miss = 0
        self.lock_cell, self.lock_t = None, -1e9
        self.kf_in, self.kf_out = KalmanCV(0.6), KalmanCV(0.3)
        self.uwb_fix = self.lora_fix = None
        self.events = deque(maxlen=400)
        self.n_escalations = 0

    # ------------------------------------------------------------- set-up
    def _threshold(self):
        """Method A threshold: half-way between the lowest difference of means
        any indoor cell shows and the highest any yard cell near the building
        shows. Needs the cross terms of a unified survey."""
        if not self.unified:
            return 5.0
        cells = self.rm.cells
        if "DI" in cells and "DO" in cells:
            # calibrated at the door, as in 4-11-4
            def dm(v):
                with np.errstate(all="ignore"):
                    return np.nanmean(v[self.bi]) - np.nanmean(v[self.yi])
            return 0.5 * (dm(cells["DI"]["vec"]) + dm(cells["DO"]["vec"]))
        s = self.site
        din, dout = [], []
        for k in self.U_keys:
            c = self.rm.cells[k]
            v = c["vec"]
            with np.errstate(all="ignore"):
                d = np.nanmean(v[self.bi]) - np.nanmean(v[self.yi])
            if math.isnan(d):
                continue
            if c["kind"] == "indoor":
                din.append(d)
            elif -16.0 < s.envelope_depth(c["x"], c["y"]) < 0:
                dout.append(d)
        if not din or not dout:
            return 5.0
        lo, hi = min(din), max(dout)
        return 0.5 * (lo + hi) if lo > hi else 0.5 * (np.median(din) + np.median(dout))

    def log(self, t, text):
        self.events.append((t, text))

    # ------------------------------------------------------------- report
    def observation(self, t):
        v = np.full(len(self.buf), np.nan)
        for i, q in enumerate(self.buf):
            while q and t - q[0][0] > C.RSSI_WINDOW_S:
                q.popleft()
            if q:
                v[i] = sum(r for _, r in q) / len(q)
        return v

    def on_report(self, rep, t):
        """rep: {"rx": bool, "gw": {radio id: rssi}, "rounds": [(t_offset,
        {anchor short: range m}), ...]} -- the sink's JSON, decoded."""
        new = 0
        for gid, rssi in rep.get("gw", {}).items():
            i = self.col.get(int(gid))
            if i is not None and rssi > C.FLOOR_DBM:
                self.buf[i].append((t, float(rssi)))
                new += 1
        obs = self.observation(t)
        out = {"cmd": None, "lora_fix": None, "uwb_fixes": [], "obs": obs}
        if new:
            self._io_detect(obs, t)
        indoor_mode = self.fsm in ("ENTERING", "INDOOR", "LEAVING")
        if not indoor_mode or self.fsm == "LEAVING":
            out["lora_fix"] = self._outdoor_fix(obs, t)
        if indoor_mode:
            if new or self.zone is None:
                self._classify(obs)
            for dt, rng in rep.get("rounds", []):
                f = self._closed_loop(rng, t + dt)
                if f:
                    out["uwb_fixes"].append(f)
        self._fsm_uwb(bool(out["uwb_fixes"]), t)
        self.want = self._wake_list(t) if self.fsm != "OUTDOOR" else []
        if rep.get("rx") and self.auto_command:
            out["cmd"] = self._command(t)
        return out

    # ------------------------------------------------------------- 2: in or out
    def _io_detect(self, obs, t):
        b, y = obs[self.bi], obs[self.yi]
        if np.sum(~np.isnan(b)) >= 2 and np.sum(~np.isnan(y)) >= 2:
            self.D = float(np.nanmean(b) - np.nanmean(y))
            if self.D > self.thr + C.IO_HYST_DB:
                self.io_a = 1
            elif self.D < self.thr - C.IO_HYST_DB:
                self.io_a = 0
        if self.unified:
            d = rms_distance(obs, self.U_fp)
            if np.isfinite(d).any():
                self.io_b = 1 if self.U_kind[int(np.argmin(d))] == "indoor" else 0
            self.io_f = self.io_a if self.io_a == self.io_b else self.io_f
        else:
            self.io_f = self.io_a
        self._fsm_io(t)

    def _fsm_io(self, t):
        f, s = self.io_f, self.fsm
        if s == "OUTDOOR":
            self.fsm_count = self.fsm_count + 1 if f == 1 else 0
            if self.fsm_count >= C.IO_CONFIRM:
                self._go("ENTERING", t)
        elif s == "ENTERING":
            self.fsm_count = self.fsm_count + 1 if f == 0 else 0
            if self.fsm_count >= C.IO_CONFIRM:
                self._go("OUTDOOR", t)
        elif s == "INDOOR":
            self.fsm_count = self.fsm_count + 1 if f == 0 else 0
            if self.fsm_count >= C.IO_CONFIRM:
                self._go("LEAVING", t)
        elif s == "LEAVING":
            if f == 1:
                self._go("INDOOR", t)
            elif f == 0:
                self.fsm_count += 1
                if self.fsm_count >= C.IO_CONFIRM:
                    self._go("OUTDOOR", t)

    def _fsm_uwb(self, fixed, t):
        if fixed and self.fsm in ("ENTERING", "LEAVING") and self.io_f == 1:
            self._go("INDOOR", t)

    def _go(self, state, t):
        if state != self.fsm:
            self.log(t, "state %s -> %s" % (self.fsm, state))
        self.fsm, self.fsm_count = state, 0
        if state == "OUTDOOR":
            self.level, self.lock_cell, self.zone = 0, None, None
            self.kf_in.reset()
        if state == "ENTERING":
            self.kf_out.reset()

    # ------------------------------------------------------------- 3: outdoors
    def _outdoor_fix(self, obs, t):
        if not len(self.Y_keys):
            return None
        d = rms_distance(obs[self.yi], self.Y_fp)
        if not np.isfinite(d).any():
            return None
        # the cell label is the nearest fingerprint, as in the thesis; the
        # position is the weighted mean of the four nearest (WkNN), which a
        # moving tag needs: 7.0 m against 9.4 m for the nearest cell centre
        o = [i for i in np.argsort(d)[:OUT_KNN] if np.isfinite(d[i])]
        w = 1.0 / np.maximum(d[o], 0.3) ** 2
        xy = np.array([(self.rm.cells[self.Y_keys[i]]["x"], self.rm.cells[self.Y_keys[i]]["y"])
                       for i in o])
        p = (xy * w[:, None]).sum(axis=0) / w.sum()
        k = self.Y_keys[o[0]]
        xs, _ = self.kf_out.update(t, p, np.eye(2) * 4.5 ** 2)
        self.lora_fix = dict(t=t, key=k, x=float(p[0]), y=float(p[1]), xf=xs[0], yf=xs[1])
        return self.lora_fix

    # ------------------------------------------------------------- 4: the cell
    def _classify(self, obs):
        d = rms_distance(obs[self.bi], self.Z_fp)
        if not np.isfinite(d).any():
            return
        order = np.argsort(d)
        top = [(self.Z_keys[i], float(d[i])) for i in order[:3]]
        margin = (top[1][1] - top[0][1]) / max(top[0][1], 1e-6)
        base = [top[0][0]] if margin >= C.MARGIN_MIN else [top[0][0], top[1][0]]
        self.zone = dict(top=top, margin=margin, base=base)

    def _wake_list(self, t):
        s = self.site
        if self.policy == "lock" and self.lock_cell and t - self.lock_t < LOCK_HOLD_S:
            cells = {self.lock_cell}
            fx = self.uwb_fix
            v = self.kf_in.x[2:] if self.kf_in.x is not None else np.zeros(2)
            if fx:
                for n in s.neighbours(self.lock_cell):
                    nc = s.cell(n)
                    dx = max(nc.x0 - fx["xf"], 0, fx["xf"] - nc.x0 - nc.side)
                    dy = max(nc.y0 - fx["yf"], 0, fx["yf"] - nc.y0 - nc.side)
                    gap = math.hypot(dx, dy)
                    # speed towards that cell: the command goes out once a
                    # second, so the neighbour must be woken that far ahead
                    toward = 0.0
                    if dx > 0:
                        toward += math.copysign(1, nc.cx - fx["xf"]) * v[0]
                    if dy > 0:
                        toward += math.copysign(1, nc.cy - fx["yf"]) * v[1]
                    if gap < max(HANDOVER_MIN_M, toward * HANDOVER_S):
                        cells.add(n)
                beyond = self._beyond_anchor_wall(self.lock_cell, (fx["xf"], fx["yf"]))
                if beyond:
                    cells.add(beyond)
            return sorted(cells)
        if not self.zone:
            return sorted(self.door_cells) if self.fsm in ("ENTERING", "LEAVING") else []
        keys = list(self.zone["base"])
        if self.level >= 1:
            keys.append(self.zone["top"][2][0])
        cells = {int(k[1:]) for k in keys}
        if self.level >= 2:
            cells |= set(s.neighbours(int(self.zone["top"][0][0][1:])))
        if self.fsm in ("ENTERING", "LEAVING"):
            cells |= set(self.door_cells)
        return sorted(cells)

    def _beyond_anchor_wall(self, cell, p):
        """The neighbour on the far side of this cell's anchor wall, if the
        point is within MIRROR_STRIP_M of that wall. Two anchors on one wall
        cannot tell a point from its reflection in it; four anchors on two
        parallel walls can."""
        s = self.site
        a, b = s.anchors_of(cell)
        ex = np.array([b.x - a.x, b.y - a.y])
        ex /= np.hypot(*ex)
        ey = np.array([-ex[1], ex[0]])
        c = s.cell(cell)
        if (c.cx - a.x) * ey[0] + (c.cy - a.y) * ey[1] < 0:
            ey = -ey                                   # ey points into the cell
        dist = (p[0] - a.x) * ey[0] + (p[1] - a.y) * ey[1]
        # only a tag heading for the wall can cross it before the next command
        v = self.kf_in.x[2:] if self.kf_in.x is not None else np.zeros(2)
        toward = max(-(v[0] * ey[0] + v[1] * ey[1]), 0.0)
        if dist > max(0.8, min(MIRROR_STRIP_M, 0.3 + toward * HANDOVER_S)):
            return None
        q = np.array([c.cx, c.cy]) - ey * c.side       # one cell across the wall
        if s.inside(q[0], q[1]):
            return s.indoor_cell_at(q[0], q[1])
        # the far side is outdoors; if the door is in this wall a tag here may
        # be outside, and the cell inward is what tells the two apart
        return self._inward(cell) if cell in self.door_cells else None

    def _inward(self, cell):
        """The neighbour on the cell's own side of its anchor wall, one cell in."""
        s = self.site
        a, b = s.anchors_of(cell)
        ex = np.array([b.x - a.x, b.y - a.y])
        ex /= np.hypot(*ex)
        ey = np.array([-ex[1], ex[0]])
        c = s.cell(cell)
        if (c.cx - a.x) * ey[0] + (c.cy - a.y) * ey[1] < 0:
            ey = -ey
        q = np.array([c.cx, c.cy]) + ey * c.side
        return s.indoor_cell_at(q[0], q[1]) if s.inside(q[0], q[1]) else None

    # ------------------------------------------------------------- 6-7: ranges
    def _closed_loop(self, rng, t):
        s = self.site
        if not self.awake:
            return None
        settling = t - self.awake_t < C.ESCALATE_AFTER_S
        ranges = {(int(k, 0) if isinstance(k, str) else int(k)): float(v)
                  for k, v in rng.items()}
        known = [(s.anchor_by_short[k], r) for k, r in ranges.items()
                 if k in s.anchor_by_short and s.anchor_by_short[k].cell in self.awake]
        pred = self.kf_in.predict(t) if self.kf_in.x is not None and \
            t - self.kf_in.t < TRACK_HOLD_S else None
        fix, proof = None, None

        if len(known) >= 3:
            fix, proof = self._fix_many(known, pred)
        elif len(known) == 2 and known[0][0].cell == known[1][0].cell:
            fix, proof = self._fix_pair(known, pred)
        elif known:
            lim = s.diagonal + 0.3
            far = [(a, r) for a, r in known if r > lim]
            if far:
                proof = "range %.1f m from %s > %.1f m" % (far[0][1], far[0][0].label, lim)

        if fix is not None:
            x, y, R, how = fix
            cell = s.indoor_cell_at(min(max(x, s.bx0), s.bx0 + s.bside),
                                    min(max(y, s.by0), s.by0 + s.bside))
            if self.level:
                self.log(t, "closed loop: tag found in Z%d, escalation cleared" % cell)
            self.level, self.miss = 0, 0
            if self.lock_cell != cell:
                self.log(t, "UWB lock on Z%d (%s)" % (cell, how))
            self.lock_cell, self.lock_t = cell, t
            xs, _ = self.kf_in.update(t, (x, y), R)
            self.uwb_fix = dict(t=t, cell=cell, x=x, y=y, xf=xs[0], yf=xs[1], how=how,
                                sx=math.sqrt(max(R[0, 0], 0)), sy=math.sqrt(max(R[1, 1], 0)))
            return self.uwb_fix
        if settling:
            return None
        self.miss += 1
        if (proof or self.miss >= 3) and self.level < C.MAX_ESCALATION \
                and t - self.level_t > 0.8:
            self.level += 1
            self.level_t = t
            self.n_escalations += 1
            self.lock_cell = None
            self.log(t, "closed loop: %s -> escalate to level %d"
                     % (proof or "no consistent pair", self.level))
        return None

    def _fix_pair(self, known, pred):
        """One woken cell. Theorem 3-1 picks the root -- unless the tag is being
        tracked and the other root is where its track leads: then it has walked
        out through the anchor wall and the mirror root is the true one."""
        s = self.site
        (a, r1), (b, r2) = sorted(known, key=lambda k: k[0].role)
        if self.fsm in ("ENTERING", "LEAVING") and a.cell in self.door_cells:
            # the door is in this pair's anchor wall: a tag just outside is its
            # exact mirror image, so only three or more anchors may decide here
            return None, None
        c = s.cell(a.cell)
        lim = s.diagonal + 0.3
        if max(r1, r2) > lim:
            return None, "range %.1f m from Z%d > %.1f m" % (max(r1, r2), a.cell, lim)
        pp, pm, fr, deg = pair_roots((a.x, a.y), (b.x, b.y), r1, r2)
        ey = fr[1]
        toward = (c.cx - a.x) * ey[0] + (c.cy - a.y) * ey[1] >= 0
        p, q = (pp, pm) if toward else (pm, pp)
        how = "pair"
        if pred is not None and np.hypot(*(q - pred)) + 0.5 < np.hypot(*(p - pred)):
            p, how = q, "pair, track across the anchor wall"
        beyond = self._beyond_anchor_wall(a.cell, p)
        if beyond in self.awake and fr[4] < MIRROR_STRIP_M:
            # the far cell has been woken for exactly this case and will answer
            # within a few rounds; a pair alone here may be a reflection
            return None, None
        R = pair_cov(r1, r2, fr)
        inside = min(p[0] - c.x0, c.x0 + c.side - p[0], p[1] - c.y0, c.y0 + c.side - p[1])
        if how == "pair" and inside < -C.WALL_MARGIN_M:
            return None, "fix outside %s by %.1f m" % (c.key, -inside)
        return (float(p[0]), float(p[1]), R, how), None

    def _fix_many(self, known, pred):
        """Two or more cells awake: weighted least squares, started from every
        pair root and from the track, lowest residual wins."""
        s = self.site
        A = [(a.x, a.y) for a, _ in known]
        r = [x for _, x in known]
        starts = [pred] if pred is not None else []
        by_cell = {}
        for a, x in known:
            by_cell.setdefault(a.cell, {})[a.role] = (a, x)
        for cell, d in by_cell.items():
            if "A" in d and "B" in d:
                (a, r1), (b, r2) = d["A"], d["B"]
                pp, pm, _, _ = pair_roots((a.x, a.y), (b.x, b.y), r1, r2)
                starts += [pp, pm]
        if not starts:
            starts = [np.array([s.cell(c).cx, s.cell(c).cy]) for c in self.awake]
        def solutions(A, r):
            sols = []
            for x0 in starts:
                p, cov, rms = solve_ls(A, r, x0)
                if all(np.hypot(*(p - q[0])) > 0.5 for q in sols):
                    sols.append((p, cov, rms))
            return sorted(sols, key=lambda q: q[2])

        def best_of(A, r):
            sols = solutions(A, r)
            best = sols[0]
            rivals = [q for q in sols[1:] if q[2] < best[2] + 0.05]
            if rivals:
                # anchors nearly in a row: a point and its reflection fit alike;
                # only the track can say which, and without one there is no fix
                if pred is None:
                    return best[0], best[1], float("inf")
                best = min([best] + rivals, key=lambda q: np.hypot(*(q[0] - pred)))
            return best

        p, cov, rms = best_of(A, r)
        if math.isinf(rms):
            return None, None                   # ambiguous, not wrong
        # a range through an inner wall runs long; with four or more anchors
        # the worst one can be left out and the rest still fix the tag
        while rms > LS_RESID_M and len(A) >= 4:
            res = np.abs(np.asarray(r) - np.hypot(*(p - np.asarray(A, float)).T))
            k = int(np.argmax(res))
            A, r = A[:k] + A[k + 1:], r[:k] + r[k + 1:]
            p, cov, rms = best_of(A, r)
        m = C.WALL_MARGIN_M
        inside = (s.bx0 - m <= p[0] <= s.bx0 + s.bside + m and
                  s.by0 - m <= p[1] <= s.by0 + s.bside + m)
        if rms > LS_RESID_M or not inside:
            return None, "least squares residual %.2f m" % rms
        return (float(p[0]), float(p[1]), cov, "least squares, %d anchors" % len(A)), None

    # ------------------------------------------------------------- 5: command
    def next_command(self):
        """The wake list the server wants in force next, without committing."""
        mode = 1 if self.fsm in ("ENTERING", "INDOOR", "LEAVING") else 0
        self.cmd_seq = (self.cmd_seq + 1) & 0xFF
        return dict(seq=self.cmd_seq, tag=self.tag_id, mode=mode, cells=list(self.want))

    def command_sent(self, cmd, t):
        """The wake list went out on the air at time t: it is now in force."""
        cells = sorted(cmd["cells"])
        if cells != self.awake:
            self.log(t, "wake list %s" % (", ".join("Z%d" % c for c in cells) or "empty"))
            self.awake, self.awake_t, self.miss = cells, t, 0

    def _command(self, t):
        cmd = self.next_command()
        self.command_sent(cmd, t)
        return cmd


if __name__ == "__main__":
    x, y, R, deg = solve_pair((0, 0), (7.5, 0), math.hypot(3, 4), math.hypot(4.5, 4), (3.75, 3.75))
    assert abs(x - 3) < 1e-9 and abs(y - 4) < 1e-9 and not deg
    x, y, R, deg = solve_pair((0, 0), (7.5, 0), math.hypot(3, 4), math.hypot(4.5, 4), (3.75, -3.75))
    assert abs(y + 4) < 1e-9
    A = [(0, 0), (7.5, 0), (0, 7.5), (7.5, 7.5)]
    tgt = np.array([2.0, 5.0])
    p, cov, rms = solve_ls(A, [np.hypot(*(tgt - a)) for a in A], (4, 4))
    assert np.hypot(*(p - tgt)) < 1e-6 and rms < 1e-6
    d = rms_distance(np.array([-60.0, np.nan, -80.0, -70.0]),
                     np.array([[-60.0, -50.0, -80.0, -70.0], [-61.0, np.nan, -79.0, -71.0]]))
    assert d[0] == 0 and abs(d[1] - 1) < 1e-9
    kf = KalmanCV()
    for k in range(20):
        p, _ = kf.update(k * 0.1, (1.0 + 0.14 * k, 2.0), np.eye(2) * 0.01)
    assert abs(p[0] - (1.0 + 0.14 * 19)) < 0.05
    print("positioning core ok")
