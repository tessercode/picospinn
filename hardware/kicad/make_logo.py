#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-P-2.0
# Copyright 2026 Lucas S. Hindman
"""
Turn a logo (PNG with transparency, or SVG) into silkscreen polygons.

    make_logo.py IMAGE --width MM --mode alpha|dark [--thicken MM] [--name NAME]
                 [--footprint OUT.kicad_mod] [--board-polys OUT.txt --at X Y --layer B.SilkS]

  --mode alpha   every visible pixel is silk (logos drawn light on a transparent background)
  --mode knockout  as alpha, but a coloured shape enclosed by white artwork (e.g. a letter drawn
                 inside a filled shape) is cut out of the silk, so it still reads in one colour
  --mode dark    dark pixels are silk (logos drawn dark on a light background); faint fills drop out
  --thicken      grow every feature by this much on each side, so hairlines reach the fab's minimum
                 silkscreen width (~0.15 mm)
  --svg-stroke   multiply SVG stroke widths before rendering (thin strokes at small sizes)

Outputs a KiCad footprint (polygons on F.SilkS, for reuse) and/or board graphics (gr_poly) placed
with the top-left corner at X Y, mirrored when the layer is B.SilkS so it reads from the back.
Polygons with holes are split along vertical cuts into hole-free pieces (KiCad polygons have no
holes). Needs numpy, Pillow, scikit-image, shapely; SVG input needs rsvg-convert.
"""
import argparse
import os
import re
import subprocess
import tempfile
import uuid

import numpy as np
from PIL import Image
from scipy import ndimage
from shapely.geometry import LineString, Polygon
from shapely.ops import split, unary_union
from skimage import measure


def load(path, px_per_mm, width_mm, svg_stroke):
    if path.lower().endswith(".svg"):
        svg = open(path).read()
        if svg_stroke != 1.0:
            svg = re.sub(r'stroke-width="([\d.]+)"', lambda m: f'stroke-width="{float(m.group(1)) * svg_stroke:g}"', svg)
        m = re.search(r'viewBox="[\d.\s-]+?([\d.]+)\s+([\d.]+)"', svg)
        vb_w = float(m.group(1))
        with tempfile.TemporaryDirectory() as d:
            src, out = os.path.join(d, "in.svg"), os.path.join(d, "out.png")
            open(src, "w").write(svg)
            subprocess.run(["rsvg-convert", "-z", str(width_mm * px_per_mm / vb_w), src, "-o", out], check=True)
            im = Image.open(out).convert("RGBA")
            im.load()
    else:
        im = Image.open(path).convert("RGBA")
        w = int(width_mm * px_per_mm)
        im = im.resize((w, int(im.height * w / im.width)), Image.LANCZOS)
    return np.asarray(im).astype(float) / 255.0


def mask_of(rgba, mode):
    a = rgba[..., 3]
    if mode == "alpha":
        return a > 0.35
    if mode == "knockout":
        vis = a > 0.35
        r, g, b = rgba[..., 0], rgba[..., 1], rgba[..., 2]
        white = vis & (r > 0.85) & (g > 0.85) & (b > 0.85)
        coloured = vis & ~white & ((np.maximum(np.maximum(r, g), b) - np.minimum(np.minimum(r, g), b)) > 0.3)
        lab, n = ndimage.label(coloured)
        cut = np.zeros_like(vis)
        for k in range(1, n + 1):
            comp = lab == k
            ring = ndimage.binary_dilation(comp, iterations=4) & ~comp
            if ring.sum() and (white[ring].mean() > 0.8):          # enclosed by white: knock it out
                cut |= ndimage.binary_dilation(comp, iterations=1)
        return vis & ~cut
    lum = 0.299 * rgba[..., 0] + 0.587 * rgba[..., 1] + 0.114 * rgba[..., 2]
    return (1.0 - lum) * a > 0.45


def polygons(mask, px_per_mm, thicken_mm, min_area_mm2=0.05, simplify_mm=0.02, keep_holes=None):
    if thicken_mm > 0:
        r = max(1, int(round(thicken_mm * px_per_mm)))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        mask = ndimage.binary_dilation(mask, structure=(xx * xx + yy * yy) <= r * r)
    # drop specks before tracing
    lab, n = ndimage.label(mask)
    if n:
        sizes = ndimage.sum(mask, lab, range(1, n + 1))
        keep = np.zeros(n + 1, bool)
        keep[1:] = sizes >= min_area_mm2 * px_per_mm * px_per_mm
        mask = keep[lab]
    padded = np.pad(mask, 1)
    # find_contours keeps the high (silk) side on a fixed hand, so a contour's orientation tells an
    # outline (one sign of area) from a hole (the other)
    outers, holes = [], []
    for c in measure.find_contours(padded.astype(float), 0.5):
        if len(c) < 4:
            continue
        pts = [((x - 1) / px_per_mm, (y - 1) / px_per_mm) for y, x in c]
        ring = Polygon(pts)
        if abs(ring.area) < 1e-6:
            continue
        signed = 0.5 * sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
        (outers if signed > 0 else holes).append(ring.buffer(0))
    if sum(p.area for p in holes) > sum(p.area for p in outers):
        outers, holes = holes, outers
    geom = unary_union(outers).difference(unary_union(holes)) if holes else unary_union(outers)
    geom = geom.simplify(simplify_mm)
    parts = [g for g in getattr(geom, "geoms", [geom]) if g.area >= min_area_mm2]
    out = []
    while parts:
        g = parts.pop()
        if g.is_empty or g.area < min_area_mm2 or g.geom_type != "Polygon":
            continue
        if not g.interiors:
            out.append(g)
            continue
        hb = g.interiors[0].bounds
        x = (hb[0] + hb[2]) / 2                      # a vertical cut through the middle of the first hole
        minx, miny, maxx, maxy = g.bounds
        pieces = split(g, LineString([(x, miny - 1), (x, maxy + 1)])).geoms
        if len(pieces) < 2:                          # (cannot happen for a cut through a hole; be safe)
            out.append(Polygon(g.exterior))
            continue
        for piece in pieces:
            parts.append(piece)
    return out


def size_of(polys):
    u = unary_union(polys)
    return u.bounds


def footprint(name, polys, descr):
    minx, miny, maxx, maxy = size_of(polys)
    cx, cy = (minx + maxx) / 2, (miny + maxy) / 2
    lines = [f'(footprint "{name}" (version 20221018) (generator picospinn_logo)', '  (layer "F.Cu")',
             f'  (descr "{descr}")', '  (attr board_only exclude_from_pos_files exclude_from_bom)',
             f'  (fp_text reference "REF**" (at 0 {maxy - cy + 1.5:.3f}) (layer "F.SilkS") hide (effects (font (size 1 1) (thickness 0.15))))',
             f'  (fp_text value "{name}" (at 0 {maxy - cy + 3:.3f}) (layer "F.Fab") hide (effects (font (size 1 1) (thickness 0.15))))']
    for p in polys:
        pts = " ".join(f"(xy {x - cx:.3f} {y - cy:.3f})" for x, y in list(p.exterior.coords)[:-1])
        lines.append(f'  (fp_poly (pts {pts}) (stroke (width 0) (type solid)) (fill solid) (layer "F.SilkS"))')
    lines.append(")")
    return "\n".join(lines) + "\n"


def board_polys(polys, x0, y0, layer):
    minx, miny, maxx, maxy = size_of(polys)
    w = maxx - minx
    out = []
    for p in polys:
        pts = []
        for x, y in list(p.exterior.coords)[:-1]:
            u = (x - minx) if layer.startswith("F") else (w - (x - minx))     # mirror on the back
            pts.append(f"(xy {x0 + u:.3f} {y0 + (y - miny):.3f})")
        out.append("\t(gr_poly\n\t\t(pts\n\t\t\t" + " ".join(pts) + "\n\t\t)\n\t\t(stroke\n\t\t\t(width 0)\n\t\t\t(type solid)\n\t\t)\n"
                   f"\t\t(fill yes)\n\t\t(layer \"{layer}\")\n\t\t(uuid \"{uuid.uuid4()}\")\n\t)")
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("--width", type=float, required=True)
    ap.add_argument("--mode", choices=["alpha", "knockout", "dark"], required=True)
    ap.add_argument("--thicken", type=float, default=0.0)
    ap.add_argument("--svg-stroke", type=float, default=1.0)
    ap.add_argument("--px-per-mm", type=float, default=40.0)
    ap.add_argument("--name", default="Logo")
    ap.add_argument("--footprint")
    ap.add_argument("--board-polys")
    ap.add_argument("--at", type=float, nargs=2, default=(0.0, 0.0))
    ap.add_argument("--layer", default="B.SilkS")
    ap.add_argument("--preview")
    a = ap.parse_args()
    rgba = load(a.image, a.px_per_mm, a.width, a.svg_stroke)
    polys = polygons(mask_of(rgba, a.mode), a.px_per_mm, a.thicken)
    minx, miny, maxx, maxy = size_of(polys)
    print(f"{a.name}: {len(polys)} polygons, {maxx - minx:.2f} x {maxy - miny:.2f} mm")
    if a.footprint:
        open(a.footprint, "w").write(footprint(a.name, polys, f"Silkscreen logo from {os.path.basename(a.image)}"))
    if a.board_polys:
        open(a.board_polys, "w").write(board_polys(polys, a.at[0], a.at[1], a.layer))
    if a.preview:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8 * (maxy - miny) / (maxx - minx) + 0.3), dpi=150)
        ax.set_facecolor("#1d4d2b")
        for p in polys:
            ax.fill(*p.exterior.xy, color="white", lw=0)
        ax.set_xlim(minx - 1, maxx + 1)
        ax.set_ylim(maxy + 1, miny - 1)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        plt.savefig(a.preview, bbox_inches="tight", facecolor="#1d4d2b")


if __name__ == "__main__":
    main()
