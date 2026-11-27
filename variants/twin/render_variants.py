#!/usr/bin/env python3
"""Renders for the variant READMEs: one hero image per variant, a line-up, and close-ups.

    MUJOCO_GL=egl python3 variants/twin/render_variants.py      # -> variants/docs/*.png
"""
import os
import sys

import mujoco
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from twin import Twin  # noqa: E402

OUT = os.path.join(os.path.dirname(HERE), "docs")
W, H = 960, 1080


def shot(tw, lookat, dist, az, el, w=W, h=H):
    r = mujoco.Renderer(tw.m, h, w)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = dist, az, el
    opt = mujoco.MjvOption()
    r.update_scene(tw.d, cam, opt)
    img = r.render()
    r.close()
    return img


def posed(variant):
    tw = Twin(None, variant=variant)
    if tw.z["axes"]:                                  # carriages part-way up, arms reaching out
        tw.advance(2.5, {"pagedown"})
    tw.advance(1.0, {"w", "8"})
    tw.advance(1.0)
    return tw


def main():
    os.makedirs(OUT, exist_ok=True)
    heroes = []
    for v in ("default", "lite", "max"):
        tw = posed(v)
        img = shot(tw, [0, 0, 0.48], 2.3, 210, -14)
        Image.fromarray(img).save(os.path.join(OUT, f"{v}.png"))
        heroes.append(img)
        if v == "lite":
            Image.fromarray(shot(tw, [0, 0.0, 0.16], 1.0, 160, -8, 1280, 720)).save(os.path.join(OUT, "lite_wheels.png"))
            Image.fromarray(shot(tw, [0, 0, 0.72], 1.3, 230, -30, 1280, 720)).save(os.path.join(OUT, "lite_top.png"))
        if v == "max":
            Image.fromarray(shot(tw, [0, 0.0, 0.1], 1.1, 200, -6, 1280, 720)).save(os.path.join(OUT, "max_mecanum.png"))
            Image.fromarray(shot(tw, [0, 0.25, 0.5], 1.6, 120, -10, 1280, 720)).save(os.path.join(OUT, "max_rack.png"))
        print(f"rendered {v}", flush=True)
    crop = [h[60:, 140:-140] for h in heroes]
    Image.fromarray(np.concatenate(crop, axis=1)).save(os.path.join(OUT, "lineup.png"))
    print(f"-> {OUT}")


if __name__ == "__main__":
    main()
