# -*- coding: utf-8 -*-
"""The radio map: one fingerprint per cell, how it is surveyed, stored and drawn.

A fingerprint is a vector with one entry per gateway in site order (G1..G8,
I1..I6); NaN marks a gateway that was never heard in that cell. The same class
serves the simulator (simulated_survey) and the real server (which adds the
reports it collects while you stand in each cell).

Excel layout written and read here:
    Unified_map   key, kind, num, x, y, G1..G8, I1..I6, strongest, samples
    Indoor_map    the thesis table: cell, row, col, x, y (building frame), I1..I6
    Outdoor_map   the thesis table: cell, row, col, x, y, G1..G8
    Raw           every packet: key, sample, t, x, y, G1..I6
The loader also accepts the thesis workbook (radiomap_thesis.xlsx), which has
only the Indoor_map / Outdoor_map sheets.
"""
import math
import os
from collections import OrderedDict

import numpy as np

from . import config as C


class RadioMap:
    def __init__(self, site):
        self.site = site
        self.names = [g.name for g in site.gateways]
        self.cells = OrderedDict()          # key -> dict(kind, num, x, y, vec, n)
        self.raw = []                       # (key, sample, t, x, y, vec)
        self.source = "empty"

    # ----------------------------------------------------------- building
    def _where(self, key):
        """(kind, num, x, y, is_ref) of a cell or a reference point."""
        if key in self.site.refs:
            x, y, kind = self.site.refs[key]
            return kind, 0, x, y, True
        c = self.site.by_key[key]
        return c.kind, c.num, c.cx, c.cy, False

    def add(self, key, samples, t0=0.0, dt=1.0):
        """samples: list of vectors (one per packet), FLOOR or NaN = not heard."""
        kind, num, x, y, ref = self._where(key)
        a = np.array(samples, dtype=float)
        a[a <= C.FLOOR_DBM] = np.nan
        with np.errstate(all="ignore"):
            vec = np.nanmean(a, axis=0)
        self.cells[key] = dict(kind=kind, num=num, x=x, y=y, ref=ref,
                               vec=np.round(vec, 1), n=len(samples))
        for k, v in enumerate(samples):
            self.raw.append((key, k + 1, round(t0 + k * dt + 0.4, 1), x, y,
                             [None if (isinstance(x, float) and math.isnan(x)) else
                              int(round(x)) for x in v]))

    def __len__(self):
        return len(self.cells)

    @property
    def complete(self):
        need = {c.key for c in self.site.indoor} | {c.key for c in self.site.yard_cells}
        return need.issubset(self.cells)

    def matrix(self, kind=None, cols=None, refs=False):
        """Fingerprints of one kind; reference points only when asked (the
        unified map uses them, the cell classifiers must not)."""
        keys = [k for k, c in self.cells.items()
                if (kind is None or c["kind"] == kind) and (refs or not c.get("ref"))]
        m = np.array([self.cells[k]["vec"] for k in keys]) if keys else np.zeros((0, len(self.names)))
        if cols is not None and len(keys):
            m = m[:, cols]
        return keys, m

    def has_cross_terms(self):
        """True when indoor cells know the yard gateways and vice versa, which
        the unified (method B) classifier needs."""
        yi = [i for i, g in enumerate(self.site.gateways) if g.where == "yard"]
        for c in self.cells.values():
            if c["kind"] == "indoor" and np.all(np.isnan(c["vec"][yi])):
                return False
        return len(self.cells) > 0

    # ----------------------------------------------------------- Excel
    def save_excel(self, path, figure_png=None):
        from openpyxl import Workbook
        from openpyxl.drawing.image import Image as XLImage
        from openpyxl.formatting.rule import ColorScaleRule
        from openpyxl.styles import Alignment, Font, PatternFill
        from openpyxl.utils import get_column_letter

        head, fill = Font(bold=True, color="FFFFFF"), PatternFill("solid", fgColor="1A5FB4")
        scale = ColorScaleRule(start_type="num", start_value=-95, start_color="5E3C99",
                               mid_type="num", mid_value=-75, mid_color="F7F7F7",
                               end_type="num", end_value=-55, end_color="E66101")

        def hdr(ws, labels):
            ws.append(labels)
            for c in ws[1]:
                c.font, c.fill = head, fill
                c.alignment = Alignment(horizontal="center")
            ws.freeze_panes = "A2"

        def val(v):
            return None if v is None or (isinstance(v, float) and math.isnan(v)) else float(v)

        s = self.site
        wb = Workbook()
        ws = wb.active
        ws.title = "README"
        for line in (
                "Radio map written by the v2 simulator / server",
                "source: %s" % self.source,
                "one fingerprint per cell = mean of the packets collected while standing "
                "in the cell centre",
                "columns G1..G8 = yard gateways, I1..I6 = building gateways (dBm); "
                "empty = never heard",
                "channel: n=%.1f, P0=%.0f dBm, shadowing %.1f dB, noise %.1f dB, "
                "wall %.0f dB" % (C.PLE, C.P0_DBM, C.SHADOW_DB, C.MEAS_DB, C.WALL_DB)):
            ws.append([line])
        ws.column_dimensions["A"].width = 100

        ws = wb.create_sheet("Gateways")
        hdr(ws, ["radio id", "name", "where", "x (m)", "y (m)"])
        for g in s.gateways:
            ws.append([g.id, g.name, g.where, g.x, g.y])

        ws = wb.create_sheet("Unified_map")
        hdr(ws, ["key", "kind", "num", "x (m)", "y (m)"] + self.names + ["strongest", "samples"])
        for k, c in self.cells.items():
            v = c["vec"]
            best = self.names[int(np.nanargmax(v))] if np.any(~np.isnan(v)) else ""
            ws.append([k, c["kind"], c["num"], c["x"], c["y"]] + [val(x) for x in v]
                      + [best, c["n"]])
        ws.conditional_formatting.add("F2:%s%d" % (get_column_letter(5 + len(self.names)),
                                                   len(self.cells) + 1), scale)

        bi = [i for i, g in enumerate(s.gateways) if g.where == "building"]
        yi = [i for i, g in enumerate(s.gateways) if g.where == "yard"]
        ws = wb.create_sheet("Indoor_map")
        hdr(ws, ["cell", "row", "col", "x (m)", "y (m)"] + [self.names[i] for i in bi]
            + ["strongest", "samples"])
        for c in s.indoor:
            if c.key not in self.cells:
                continue
            v = self.cells[c.key]["vec"][bi]
            ws.append([c.num, (c.num - 1) // s.ncell + 1, (c.num - 1) % s.ncell + 1,
                       c.cx - s.bx0, c.cy - s.by0] + [val(x) for x in v]
                      + [self.names[bi[int(np.nanargmax(v))]], self.cells[c.key]["n"]])
        ws.conditional_formatting.add("F2:K%d" % (s.ncell ** 2 + 1), scale)

        ws = wb.create_sheet("Outdoor_map")
        hdr(ws, ["cell", "row", "col", "x (m)", "y (m)"] + [self.names[i] for i in yi]
            + ["strongest", "samples"])
        for c in s.yard_cells:
            if c.key not in self.cells:
                continue
            v = self.cells[c.key]["vec"][yi]
            ws.append([c.num, (c.num - 1) // s.yard_n + 1, (c.num - 1) % s.yard_n + 1,
                       c.cx, c.cy] + [val(x) for x in v]
                      + [self.names[yi[int(np.nanargmax(v))]], self.cells[c.key]["n"]])
        ws.conditional_formatting.add("F2:M%d" % (len(s.yard_cells) + 1), scale)

        ws = wb.create_sheet("Raw")
        hdr(ws, ["key", "sample", "t (s)", "x (m)", "y (m)"] + self.names)
        for key, k, t, x, y, v in self.raw:
            ws.append([key, k, t, x, y] + list(v))

        if figure_png and os.path.exists(figure_png):
            ws = wb.create_sheet("Figure")
            im = XLImage(figure_png)
            im.width, im.height = int(im.width * 0.5), int(im.height * 0.5)
            ws.add_image(im, "A1")
        wb.save(path)

    @classmethod
    def load_excel(cls, site, path):
        from openpyxl import load_workbook
        wb = load_workbook(path, read_only=True, data_only=True)
        rm = cls(site)
        rm.source = os.path.basename(path)
        idx = {n: i for i, n in enumerate(rm.names)}

        def fnum(v):
            return float("nan") if v is None or v == "" else float(v)

        if "Unified_map" in wb.sheetnames:
            rows = list(wb["Unified_map"].iter_rows(values_only=True))
            head = list(rows[0])
            for r in rows[1:]:
                if not r or r[0] is None:
                    continue
                key = str(r[0])
                vec = np.full(len(rm.names), np.nan)
                for n, j in idx.items():
                    if n in head:
                        vec[j] = fnum(r[head.index(n)])
                kind, num, x, y, ref = rm._where(key)
                rm.cells[key] = dict(kind=kind, num=num, x=x, y=y, ref=ref,
                                     vec=vec, n=int(r[head.index("samples")] or 0))
            return rm

        # the thesis workbook: indoor cells know only I1..I6, yard cells only G1..G8
        for sheet, prefix, kind in (("Indoor_map", "Z", "indoor"), ("Outdoor_map", "Y", "yard")):
            if sheet not in wb.sheetnames:
                continue
            rows = list(wb[sheet].iter_rows(values_only=True))
            head = list(rows[0])
            for r in rows[1:]:
                if not r or r[0] is None:
                    continue
                key = "%s%d" % (prefix, int(r[0]))
                cell = site.by_key.get(key)
                if cell is None:
                    continue
                if kind == "yard" and site.inside(cell.cx, cell.cy, strict=False):
                    continue            # you cannot stand there and be outdoors
                vec = np.full(len(rm.names), np.nan)
                for n, j in idx.items():
                    if n in head:
                        vec[j] = fnum(r[head.index(n)])
                n_s = r[head.index("samples")] if "samples" in head else 40
                rm.cells[key] = dict(kind=kind, num=cell.num, x=cell.cx, y=cell.cy,
                                     vec=vec, n=int(n_s or 0))
        return rm

    # ----------------------------------------------------------- figure
    def figure(self, fig=None):
        """The whole site on the left, the building with every gateway on the
        right -- the two views of the thesis figures, drawn from this map."""
        import matplotlib.pyplot as plt
        s = self.site
        if fig is None:
            fig = plt.figure(figsize=(14.0, 6.6))
        fig.clf()
        ax1, ax2 = fig.add_subplot(1, 2, 1), fig.add_subplot(1, 2, 2)
        yi = [i for i, g in enumerate(s.gateways) if g.where == "yard"]
        bi = [i for i, g in enumerate(s.gateways) if g.where == "building"]
        cmap = plt.get_cmap("magma")
        vmin, vmax = -90.0, -55.0

        def colour(v):
            return cmap((min(max(v, vmin), vmax) - vmin) / (vmax - vmin))

        for c in s.yard_cells:
            if c.key not in self.cells:
                continue
            v = self.cells[c.key]["vec"][yi]
            if np.all(np.isnan(v)):
                continue
            j = int(np.nanargmax(v))
            ax1.add_patch(plt.Rectangle((c.x0, c.y0), c.side, c.side, fc=colour(v[j]),
                                        ec="#37474f", lw=0.4, alpha=0.8))
            ax1.text(c.cx, c.cy + 1.5, "%.0f" % v[j], ha="center", va="center", fontsize=6.4)
            ax1.text(c.cx, c.cy - 2.2, self.names[yi[j]], ha="center", va="center",
                     fontsize=5.4, color="#37474f")
        for c in s.indoor:
            if c.key not in self.cells:
                continue
            v = self.cells[c.key]["vec"][bi]
            j = int(np.nanargmax(v))
            ax1.add_patch(plt.Rectangle((c.x0, c.y0), c.side, c.side, fc=colour(v[j]),
                                        ec="#102027", lw=0.8))
            ax1.text(c.cx, c.cy, c.key, ha="center", va="center", fontsize=5.6,
                     weight="bold")
            ax2.add_patch(plt.Rectangle((c.x0, c.y0), c.side, c.side, fc=colour(v[j]),
                                        ec="#102027", lw=0.9, alpha=0.55))
            ax2.text(c.cx, c.y0 + c.side * 0.9, c.key, ha="center", va="top",
                     fontsize=8, weight="bold")
            for k, i in enumerate(bi):
                x = self.cells[c.key]["vec"][i]
                ax2.text(c.cx, c.y0 + c.side * (0.72 - 0.11 * k),
                         "%s %s" % (self.names[i], "--" if math.isnan(x) else "%.1f" % x),
                         ha="center", va="center", fontsize=6.6, color="#1a237e")
        ax1.add_patch(plt.Rectangle((s.bx0, s.by0), s.bside, s.bside, fill=False,
                                    ec="#102027", lw=1.6))
        for g in s.gateways:
            for ax in (ax1, ax2) if g.where == "building" else (ax1,):
                ax.plot(g.x, g.y, "^", ms=9 if ax is ax1 else 11, color="#b71c1c",
                        mec="white", zorder=5, clip_on=False)
                ax.annotate(g.name, (g.x, g.y), xytext=(4, 4), textcoords="offset points",
                            fontsize=7.5, color="#b71c1c", weight="bold",
                            annotation_clip=False)
        for a in s.anchors:
            ax2.plot(a.x, a.y, "s", ms=3.4, color="#1a7f5a" if a.role == "A" else "#6a1b9a")
        ax1.set_xlim(-3, s.yard + 3)
        ax1.set_ylim(-3, s.yard + 3)
        ax1.set_aspect("equal")
        ax1.set_title("Whole site: strongest gateway and its mean power per cell (dBm)",
                      fontsize=9.5)
        pad = 2.5
        ax2.set_xlim(s.bx0 - pad, s.bx0 + s.bside + pad)
        ax2.set_ylim(s.by0 - pad, s.by0 + s.bside + pad)
        ax2.set_aspect("equal")
        ax2.set_title("Building: mean power from every building gateway, 16 cells of "
                      "%.1f m" % s.cside, fontsize=9.5)
        for ax in (ax1, ax2):
            ax.set_xlabel("x (m)")
            ax.set_ylabel("y (m)")
        sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(vmin, vmax))
        fig.colorbar(sm, ax=[ax1, ax2], shrink=0.8, pad=0.02,
                     label="received power (dBm)")
        return fig


def simulated_survey(site, n_samples=40, seed=C.SEED):
    """Walk the survey, cell by cell, in the thesis order. A generator: it yields
    (done, total, cell, rmap) after each cell so a window can animate it.

    Indoor cells take their building-gateway values from the building channel
    and yard cells their yard-gateway values from the yard channel, each drawn
    in exactly the order the thesis drew them -- so those columns reproduce the
    thesis tables. The cross terms (yard gateways heard indoors through the wall,
    building gateways heard from the yard) come from a separate generator so they
    cannot disturb that order."""
    from .channel import RadioSite
    rs = RadioSite(site, seed)                  # fresh generators every survey
    rm = RadioMap(site)
    rm.source = "simulated survey, %d samples per cell, seed %d" % (n_samples, seed)
    ny = rs.n_yard
    total = len(site.indoor) + len(site.yard_all)   # + the two door points
    done = 0
    for c in site.indoor:
        samples = []
        for _ in range(n_samples):
            b = rs.in_ch.observe(c.cx - site.bx0, c.cy - site.by0, 1)
            y = np.round(rs.mean(c.cx, c.cy)[:ny] + rs.cross.normal(0, C.MEAS_DB, ny))
            y[y < C.SENSITIVITY_DBM] = np.nan
            samples.append(np.concatenate([y, b]))
        rm.add(c.key, samples)
        done += 1
        yield done, total, c, rm
    keep = {c.key for c in site.yard_cells}
    for c in site.yard_all:
        samples = []
        for _ in range(n_samples):
            y = rs.out_ch.observe(c.cx, c.cy, 1)      # drawn even when discarded
            if c.key in keep:
                b = np.round(rs.mean(c.cx, c.cy)[ny:] +
                             rs.cross.normal(0, C.MEAS_DB, len(site.bld_gw)))
                b[b < C.SENSITIVITY_DBM] = np.nan
                samples.append(np.concatenate([y, b]))
        if c.key in keep:
            rm.add(c.key, samples)
        done += 1
        yield done, total, c, rm
    # the door: 3 m out and 3 m in, where the indoor/outdoor threshold is set
    for key, (x, y, kind) in site.refs.items():
        samples = [np.round(rs.mean(x, y) + rs.cross.normal(0, C.MEAS_DB, ny + len(site.bld_gw)))
                   for _ in range(n_samples)]
        rm.add(key, samples)
