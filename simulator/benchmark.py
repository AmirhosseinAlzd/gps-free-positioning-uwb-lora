# -*- coding: utf-8 -*-
"""The static-point study of thesis section 4-11, rerun on whatever radio map
the simulator has.

The walking scenario and this study answer different questions. The scenario
asks what the system delivers to a person who keeps moving, loses packets to
collisions and to its own transmissions, and crosses a cell edge every few
seconds. This asks what the classifier can do at a standing point with five
packets averaged -- which is what the thesis tables report. Showing both side
by side is what lets the two sets of numbers be compared honestly.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core import config as C                      # noqa: E402
from core.channel import RadioSite, mismatch_db   # noqa: E402
from core.positioning import rms_distance         # noqa: E402

N_POINTS, N_FIX, N_AVG = 60, 25, 5


def _study(ch, fps, centres, keys, side, n_cells_side, x0, y0, rho, seed, avoid=None):
    rng = np.random.default_rng(seed)
    mis = mismatch_db(rho)
    errs, top1 = [], 0
    top2 = top3 = tot = 0
    for _ in range(N_POINTS):
        tx = rng.uniform(0.05 * side, 0.95 * side)
        ty = rng.uniform(0.05 * side, 0.95 * side)
        while avoid is not None and avoid(tx, ty):      # the yard, not the building
            tx = rng.uniform(0.05 * side, 0.95 * side)
            ty = rng.uniform(0.05 * side, 0.95 * side)
        c = min(int(tx / (side / n_cells_side)), n_cells_side - 1)
        r = min(int(ty / (side / n_cells_side)), n_cells_side - 1)
        truth = r * n_cells_side + c + 1
        for _ in range(N_FIX):
            m = ch.mean_rssi(tx, ty)
            obs = np.round(m + rng.normal(0, C.MEAS_DB / math.sqrt(N_AVG), len(m))
                           + rng.normal(0, mis, len(m)))
            d = rms_distance(obs, fps)
            o = np.argsort(d)
            best = [keys[i] for i in o[:3]]
            p = centres[o[0]]
            errs.append(math.hypot(p[0] - x0 - tx, p[1] - y0 - ty))
            tot += 1
            top1 += best[0] == truth
            top2 += truth in best[:2]
            top3 += truth in best[:3]
    e = np.array(errs)
    return dict(rmse=float(np.sqrt(np.mean(e ** 2))), top1=100.0 * top1 / tot,
                top2=100.0 * top2 / tot, top3=100.0 * top3 / tot)


def run(site, rmap, rhos=(1.0, 0.85)):
    """Indoor on the building channel, outdoor on the yard channel, each with
    its own fingerprints -- the two separate studies of the thesis."""
    rs = RadioSite(site)
    bi = [i for i, g in enumerate(site.gateways) if g.where == "building"]
    yi = [i for i, g in enumerate(site.gateways) if g.where == "yard"]
    zk, zfp = rmap.matrix("indoor", bi)
    yk, yfp = rmap.matrix("yard", yi)
    zc = [(rmap.cells[k]["x"], rmap.cells[k]["y"]) for k in zk]
    yc = [(rmap.cells[k]["x"], rmap.cells[k]["y"]) for k in yk]
    zn = [int(k[1:]) for k in zk]
    yn = [int(k[1:]) for k in yk]
    rows = []
    for rho in rhos:
        ind = _study(rs.in_ch, zfp, zc, zn, site.bside, site.ncell, site.bx0, site.by0,
                     rho, C.SEED + 23)
        out = _study(rs.out_ch, yfp, yc, yn, site.yard, site.yard_n, 0.0, 0.0,
                     rho, C.SEED + 23, avoid=lambda x, y: site.inside(x, y, strict=False))
        rows.append(dict(rho=rho, indoor=ind, outdoor=out))
    return rows


if __name__ == "__main__":
    from core.site import Site
    from core.radiomap import simulated_survey
    s = Site()
    for *_, rm in simulated_survey(s):
        pass
    for r in run(s, rm):
        print("rho %.2f  indoor RMSE %.2f m, top1 %.1f %%, top2 %.1f %% | outdoor RMSE %.2f m, top1 %.1f %%"
              % (r["rho"], r["indoor"]["rmse"], r["indoor"]["top1"], r["indoor"]["top2"],
                 r["outdoor"]["rmse"], r["outdoor"]["top1"]))
