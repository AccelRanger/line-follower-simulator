#!/usr/bin/env python3
"""
Turn a competition track drawing into a clean simulator track:
black line on white, with labels, logos and markers removed.

What counts as "line": dark pixels (black) and strongly coloured dark-ish
pixels (blue / red line segments, which reflectance sensors also see as
dark). Light colours (yellow curtain, orange brick, grey labels) are dropped.

    python prepare_track.py IN.png OUT.png \
        --erase 810,60,1200,120  1210,25,1470,70 \
        --draw 880,270,990,400 \
        --line-px 12

--erase x0,y0,x1,y1   paint a rectangle white (text, logos, legends)
--draw  x0,y0,x1,y1   draw a line segment, e.g. through an obstacle that
                      sits on the line, or where a marker covers it
All coordinates are image pixels (x right, y DOWN, as in any image editor).
"""
from __future__ import annotations

import argparse

import numpy as np
from PIL import Image, ImageDraw


def box(s: str) -> tuple[int, int, int, int]:
    v = [int(float(p)) for p in s.split(",")]
    if len(v) != 4:
        raise argparse.ArgumentTypeError("expected x0,y0,x1,y1")
    return tuple(v)  # type: ignore[return-value]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--erase", type=box, nargs="*", default=[])
    ap.add_argument("--draw", type=box, nargs="*", default=[])
    ap.add_argument("--line-px", type=int, default=12, help="width for --draw segments")
    ap.add_argument("--dark", type=int, default=110, help="luminance below this = line")
    args = ap.parse_args()

    a = np.asarray(Image.open(args.src).convert("RGB")).astype(np.int32)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    lum = (299 * r + 587 * g + 114 * b) // 1000
    blue = (b > 150) & (r < 100) & (g < 100)
    red = (r > 150) & (g < 80) & (b < 80)
    line = (lum < args.dark) | blue | red

    out = Image.fromarray(np.where(line, 0, 255).astype(np.uint8), "L")
    d = ImageDraw.Draw(out)
    for x0, y0, x1, y1 in args.erase:
        d.rectangle([x0, y0, x1, y1], fill=255)
    for x0, y0, x1, y1 in args.draw:
        d.line([x0, y0, x1, y1], fill=0, width=args.line_px)
    out.save(args.dst)
    print(f"saved {args.dst}  ({out.width}x{out.height})")


if __name__ == "__main__":
    main()
