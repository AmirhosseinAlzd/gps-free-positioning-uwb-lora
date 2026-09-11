# -*- coding: utf-8 -*-
"""Render the simulator window to a PNG without a screen: survey, run for a
while, then redraw every canvas item and every panel label with PIL.

Useful for documentation and for checking the drawing on a machine where
screen capture is not available.

    python snapshot.py [seconds of simulated time] [output.png]
"""
import os
import sys
import tkinter as tk

from PIL import Image, ImageDraw, ImageFont

import app as A


def font(size, bold=False):
    for name in (("consolab.ttf" if bold else "consola.ttf"), "cour.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def colour(c, default=None):
    if not c:
        return default
    return c


def render_canvas(cv, W, H):
    img = Image.new("RGB", (W, H), A.BG)
    d = ImageDraw.Draw(img)
    f = font(12)
    for item in cv.find_all():
        t = cv.type(item)
        xy = cv.coords(item)
        if t == "rectangle":
            d.rectangle(xy, fill=colour(cv.itemcget(item, "fill")),
                        outline=colour(cv.itemcget(item, "outline")),
                        width=int(float(cv.itemcget(item, "width") or 1)))
        elif t == "oval":
            d.ellipse(xy, fill=colour(cv.itemcget(item, "fill")),
                      outline=colour(cv.itemcget(item, "outline")))
        elif t == "line":
            d.line(xy, fill=colour(cv.itemcget(item, "fill"), "white"),
                   width=int(float(cv.itemcget(item, "width") or 1)))
        elif t == "polygon":
            d.polygon(xy, fill=colour(cv.itemcget(item, "fill")),
                      outline=colour(cv.itemcget(item, "outline")))
        elif t == "text":
            anchor = cv.itemcget(item, "anchor")
            txt = cv.itemcget(item, "text")
            x, y = xy
            w, h = d.textbbox((0, 0), txt, font=f)[2:]
            if anchor == "center":
                x, y = x - w / 2, y - h / 2
            elif anchor == "w":
                y -= h / 2
            elif anchor == "e":
                x, y = x - w, y - h / 2
            d.text((x, y), txt, fill=cv.itemcget(item, "fill") or "white", font=f)
    return img


def render_panel(app, W, H):
    img = Image.new("RGB", (W, H), A.PANEL_BG)
    d = ImageDraw.Draw(img)
    y = 8
    d.text((10, y), app.state_lbl.cget("text"), fill=app.state_lbl.cget("fg"), font=font(22, True))
    d.text((W - 10 - 520, y + 8), app.time_lbl.cget("text"), fill=A.DIM, font=font(12))
    y += 36
    d.text((10, y), app.phase_lbl.cget("text"), fill=A.AMBER, font=font(12, True))
    y += 22
    sections = [("indoors or outdoors?", app.io_lbl), ("cell decision and wake list", app.zone_lbl),
                ("UWB", app.uwb_lbl), ("energy", app.en_lbl), ("accuracy so far", app.acc_lbl),
                ("server log", app.log_lbl)]
    for title, lbl in sections:
        d.text((10, y), title, fill=A.INK, font=font(13, True))
        y += 18
        for line in lbl.cget("text").split("\n"):
            d.text((14, y), line, fill=lbl.cget("fg"), font=font(12))
            y += 15
        y += 6
        if title == "cell decision and wake list":
            d.text((10, y), "received power at the tag", fill=A.INK, font=font(13, True))
            y += 18
            bars = render_canvas(app.rssi_cv, W - 20, 14 * 15 + 4)
            img.paste(bars, (10, y))
            y += 14 * 15 + 8
    return img


def main():
    sim_s = float(sys.argv[1]) if len(sys.argv) > 1 else 200.0
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(A.OUT, "snapshot.png")
    app = A.App()
    app.withdraw()
    for *_, rm in A.simulated_survey(app.site):
        pass
    app.rmap = rm
    app._set_phase("ready")
    app.start_run()
    e = app.eng
    while e.t < sim_s and not e.finished:
        e.step()
    for _ in range(30):                     # let the view settle on the zoom
        app._draw()
    app.update_idletasks()
    app._panel_update()
    app.update_idletasks()
    left = render_canvas(app.cv, A.MAPW, A.MAPW)
    right = render_panel(app, 760, A.MAPW)
    img = Image.new("RGB", (A.MAPW + 760 + 12, A.MAPW), A.BG)
    img.paste(left, (0, 0))
    img.paste(right, (A.MAPW + 12, 0))
    img.save(out)
    print("wrote", out)
    app.destroy()


if __name__ == "__main__":
    main()
