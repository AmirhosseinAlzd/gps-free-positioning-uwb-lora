# -*- coding: utf-8 -*-
"""The LoRa channel of the whole site, yard and building together.

Two shadowing channels, built exactly as the thesis built them -- one for the
yard's eight gateways on the 100 m frame, one for the building's six on the
30 m frame, same seed -- so that a survey run here reproduces the thesis radio
maps to the tenth of a dB. What the thesis studied separately is joined by the
one ingredient it needed: the building envelope, which costs every link that
crosses it about 12 dB, ramped over the doorway so the transition is gradual.

Only the simulator uses this file. The real system measures the channel.
"""
import math

import numpy as np

from . import config as C


def correlated_field(n, corr_px, sigma, rng):
    """A spatially correlated Gaussian field: white noise smoothed in the
    frequency domain. Identical to the thesis generator, draw for draw."""
    w = rng.standard_normal((n, n))
    fy = np.fft.fftfreq(n)[:, None]
    fx = np.fft.fftfreq(n)[None, :]
    kernel = np.exp(-2.0 * (np.pi * max(corr_px, 0.5)) ** 2 * (fx ** 2 + fy ** 2))
    f = np.real(np.fft.ifft2(np.fft.fft2(w) * kernel))
    s = f.std()
    return f / (s if s > 1e-9 else 1.0) * sigma


class Channel:
    """Log-distance path loss with one correlated shadowing field per gateway."""

    def __init__(self, w, h, gws, seed):
        self.w, self.h = w, h
        self.gws = list(gws)
        self.rng = np.random.default_rng(seed)
        corr_px = C.SHADOW_CORR * C.FIELD_N
        self.fields = [correlated_field(C.FIELD_N, corr_px, C.SHADOW_DB, self.rng)
                       for _ in self.gws]

    def _shadow(self, k, x, y):
        n = C.FIELD_N
        gx = min(max(x / self.w, 0.0), 1.0) * (n - 1)
        gy = min(max(y / self.h, 0.0), 1.0) * (n - 1)
        i0, j0 = int(gx), int(gy)
        i1, j1 = min(i0 + 1, n - 1), min(j0 + 1, n - 1)
        tx, ty = gx - i0, gy - j0
        f = self.fields[k]
        return (f[j0, i0] * (1 - tx) * (1 - ty) + f[j0, i1] * tx * (1 - ty) +
                f[j1, i0] * (1 - tx) * ty + f[j1, i1] * tx * ty)

    def mean_rssi(self, x, y):
        out = np.empty(len(self.gws))
        for k, (gx, gy) in enumerate(self.gws):
            d = max(math.hypot(x - gx, y - gy), 0.5)
            out[k] = C.P0_DBM - 10.0 * C.PLE * math.log10(d) + self._shadow(k, x, y)
        return out

    def observe(self, x, y, n_avg=1):
        m = self.mean_rssi(x, y)
        return np.round(m + self.rng.normal(0.0, C.MEAS_DB / math.sqrt(n_avg), len(m)))


def smoothstep(t):
    t = min(max(0.5 * (t + 1.0), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


class RadioSite:
    """All fourteen gateways as the tag hears them anywhere on the site.

    Column order of every vector: the yard gateways G1..G8, then the building
    gateways I1..I6 -- the order of site.gateways.
    """

    def __init__(self, site, seed=C.SEED):
        self.site = site
        yg = [(g.x, g.y) for g in site.yard_gw]
        bg = [(g.x - site.bx0, g.y - site.by0) for g in site.bld_gw]
        self.out_ch = Channel(site.yard, site.yard, yg, seed)
        self.in_ch = Channel(site.bside, site.bside, bg, seed)
        self.n_yard, self.n_bld = len(yg), len(bg)
        rw = np.random.default_rng(seed + 77)
        n = self.n_yard + self.n_bld
        self.wall = np.maximum(rw.normal(C.WALL_DB, C.WALL_SPREAD_DB, n), 0.5)
        self.cross = np.random.default_rng(seed + 1001)   # survey noise, cross terms

    def indoor_factor(self, x, y):
        """0 well outside, 1 well inside, smooth across the doorway."""
        return smoothstep(self.site.envelope_depth(x, y) / C.APERTURE_M)

    def mean(self, x, y):
        f = self.indoor_factor(x, y)
        s = self.site
        yard = self.out_ch.mean_rssi(x, y) - self.wall[:self.n_yard] * f
        bld = (self.in_ch.mean_rssi(x - s.bx0, y - s.by0)
               - self.wall[self.n_yard:] * (1.0 - f))
        return np.concatenate([yard, bld])

    def observe(self, x, y, rng, mismatch_db=0.0):
        """One packet from every gateway, as the SX1278 reports it."""
        m = self.mean(x, y)
        v = m + rng.normal(0.0, C.MEAS_DB, len(m))
        if mismatch_db > 0:
            v = v + rng.normal(0.0, mismatch_db, len(m))
        return np.round(v)


def mismatch_db(rho):
    """Map ageing: two shadow fields correlated rho differ by this (thesis 3-3-5)."""
    return math.sqrt(max(2.0 * (1.0 - rho), 0.0)) * C.SHADOW_DB


if __name__ == "__main__":
    from .site import Site
    s = Site()
    r = RadioSite(s)
    inside, outside = r.mean(50, 50), r.mean(50, 20)
    assert inside[8:].mean() - inside[:8].mean() > outside[8:].mean() - outside[:8].mean()
    assert abs(r.indoor_factor(50, 50) - 1) < 1e-9 and r.indoor_factor(50, 20) == 0
    print("channel ok; wall losses:", np.round(r.wall, 1))
