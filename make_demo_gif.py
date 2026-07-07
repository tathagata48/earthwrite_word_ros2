#!/usr/bin/env python3
"""Assemble the sample word renders into docs/demo.gif (no robot video needed).

Cycles top-view + close-up for each sample word. Re-run after adding new
word_<WORD>_top.png / word_<WORD>_closeup.png files at the repo root.
"""
import os
from PIL import Image

ROOT = os.path.dirname(os.path.abspath(__file__))
WORDS = ["HELLO", "ITMO", "ROBOT"]
WIDTH = 900            # output width (px); frames are letterboxed to a common canvas
FRAME_MS = 1100        # per-frame duration

def load(name):
    path = os.path.join(ROOT, name)
    return Image.open(path).convert("RGB") if os.path.exists(path) else None

frames = []
for w in WORDS:
    for suffix in ("top", "closeup"):
        img = load(f"word_{w}_{suffix}.png")
        if img:
            h = round(img.height * WIDTH / img.width)
            frames.append(img.resize((WIDTH, h), Image.LANCZOS))

if not frames:
    raise SystemExit("no word_*.png files found at repo root")

# unify canvas size (max height) so the GIF doesn't jump around
canvas_h = max(f.height for f in frames)
norm = []
for f in frames:
    bg = Image.new("RGB", (WIDTH, canvas_h), (255, 255, 255))
    bg.paste(f, (0, (canvas_h - f.height) // 2))
    norm.append(bg)

os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
out = os.path.join(ROOT, "docs", "demo.gif")
norm[0].save(
    out, save_all=True, append_images=norm[1:],
    duration=FRAME_MS, loop=0, optimize=True,
)
print(f"wrote {out}  ({len(norm)} frames, {WIDTH}x{canvas_h})")
