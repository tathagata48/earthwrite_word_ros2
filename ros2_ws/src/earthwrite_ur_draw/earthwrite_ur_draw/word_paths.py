"""Single-stroke letter font + word-to-pen-path generation.

A word (1..6 chars, A-Z and space) is turned into a timed Cartesian
reference for the pen tip: hover -> pen down -> stroke -> small hop between
strokes -> ... -> hover. All other modules (IK planner, sim, rtde script)
consume the (t, xyz) knots produced here, so sim and real draw identically.

Coordinates: paper frame, origin at the paper center, x to the right,
y up the page, z above the paper surface (z=0 means "tip touching").
"""

import numpy as np

# ---- paper / motion constants (match scene_drawing.xml) --------------------
PAPER_CX, PAPER_CY = 0.50, 0.0     # paper center in the MuJoCo world
PAPER_TOP_Z = 0.019                # paper surface height in the world
TIP_R = 0.0028                     # pen tip ball radius
DRAW_HX, DRAW_HY = 0.17, 0.10      # usable half-extents on the paper

DRAW_SPEED = 0.040                 # m/s while inking
TRAVEL_SPEED = 0.100               # m/s while hopping between strokes
LIFT_SPEED = 0.030                 # m/s for pen up/down
HOP_Z = 0.015                      # small lift between strokes
HOVER_Z = 0.060                    # start/end height
DWELL = 0.15                       # settle pause at pen transitions [s]
MAX_LETTERS = 6

# ---- font -------------------------------------------------------------------


def _arc(cx, cy, rx, ry, a0, a1, n=14):
    """Sampled ellipse arc, degrees, a0->a1 (either direction)."""
    a = np.radians(np.linspace(a0, a1, n))
    return [(cx + rx * np.cos(t), cy + ry * np.sin(t)) for t in a]


# Each glyph: list of strokes; stroke = list of (x, y) in a 0..1 x 0..1 box.
FONT = {
    "A": [[(0, 0), (0.5, 1), (1, 0)], [(0.2, 0.4), (0.8, 0.4)]],
    "B": [[(0, 0), (0, 1)],
          [(0, 1), (0.6, 1)] + _arc(0.6, 0.75, 0.32, 0.25, 90, -90) + [(0.6, 0.5), (0, 0.5)],
          [(0, 0.5), (0.62, 0.5)] + _arc(0.62, 0.25, 0.36, 0.25, 90, -90) + [(0.62, 0), (0, 0)]],
    "C": [_arc(0.55, 0.5, 0.45, 0.5, 55, 305)],
    "D": [[(0, 0), (0, 1)],
          [(0, 1), (0.45, 1)] + _arc(0.45, 0.5, 0.55, 0.5, 90, -90) + [(0.45, 0), (0, 0)]],
    "E": [[(1, 1), (0, 1), (0, 0), (1, 0)], [(0, 0.5), (0.75, 0.5)]],
    "F": [[(1, 1), (0, 1), (0, 0)], [(0, 0.5), (0.7, 0.5)]],
    "G": [_arc(0.5, 0.5, 0.45, 0.5, 60, 300) + [(0.73, 0.4), (0.5, 0.4)]],
    "H": [[(0, 0), (0, 1)], [(1, 0), (1, 1)], [(0, 0.5), (1, 0.5)]],
    "I": [[(0.5, 0), (0.5, 1)], [(0.2, 1), (0.8, 1)], [(0.2, 0), (0.8, 0)]],
    "J": [[(0.7, 1), (0.7, 0.25)] + _arc(0.45, 0.25, 0.25, 0.25, 0, -180)],
    "K": [[(0, 0), (0, 1)], [(1, 1), (0, 0.4)], [(0.38, 0.62), (1, 0)]],
    "L": [[(0, 1), (0, 0), (1, 0)]],
    "M": [[(0, 0), (0, 1), (0.5, 0.4), (1, 1), (1, 0)]],
    "N": [[(0, 0), (0, 1), (1, 0), (1, 1)]],
    "O": [_arc(0.5, 0.5, 0.45, 0.5, 90, 450)],
    "P": [[(0, 0), (0, 1)],
          [(0, 1), (0.6, 1)] + _arc(0.6, 0.75, 0.36, 0.25, 90, -90) + [(0.6, 0.5), (0, 0.5)]],
    "Q": [_arc(0.5, 0.5, 0.45, 0.5, 90, 450), [(0.62, 0.28), (0.95, -0.02)]],
    "R": [[(0, 0), (0, 1)],
          [(0, 1), (0.6, 1)] + _arc(0.6, 0.75, 0.36, 0.25, 90, -90) + [(0.6, 0.5), (0, 0.5)],
          [(0.3, 0.5), (1, 0)]],
    "S": [_arc(0.5, 0.74, 0.4, 0.24, 45, 270) + _arc(0.5, 0.26, 0.42, 0.26, 90, -135)[1:]],
    "T": [[(0, 1), (1, 1)], [(0.5, 1), (0.5, 0)]],
    "U": [[(0, 1), (0, 0.28)] + _arc(0.5, 0.28, 0.5, 0.28, 180, 360) + [(1, 1)]],
    "V": [[(0, 1), (0.5, 0), (1, 1)]],
    "W": [[(0, 1), (0.25, 0), (0.5, 0.6), (0.75, 0), (1, 1)]],
    "X": [[(0, 0), (1, 1)], [(0, 1), (1, 0)]],
    "Y": [[(0, 1), (0.5, 0.5)], [(1, 1), (0.5, 0.5)], [(0.5, 0.5), (0.5, 0)]],
    "Z": [[(0, 1), (1, 1), (0, 0), (1, 0)]],
    " ": [],
}

ASPECT = 0.62        # glyph width / height
TRACKING = 1.35      # advance between letter origins, in glyph widths
MARGIN = 0.94        # fraction of the paper drawing area to use
H_MAX = 0.12         # tallest allowed letters [m]


def validate_word(word):
    word = word.strip().upper()
    if not 1 <= len(word) <= MAX_LETTERS:
        raise ValueError(f"word must be 1..{MAX_LETTERS} characters, got {len(word)}")
    bad = sorted({c for c in word if c not in FONT})
    if bad:
        raise ValueError(f"unsupported characters {bad}; use A-Z and space")
    return word


def word_strokes(word):
    """Word -> list of strokes in PAPER coordinates (meters, origin=center)."""
    word = validate_word(word)
    n = len(word)
    w = min(ASPECT * H_MAX, (2 * DRAW_HX * MARGIN) / (TRACKING * n - (TRACKING - 1)))
    h = w / ASPECT
    adv = TRACKING * w
    total_w = adv * n - (adv - w)
    x0, y0 = -total_w / 2, -h / 2
    strokes = []
    for i, ch in enumerate(word):
        ox = x0 + i * adv
        for st in FONT[ch]:
            strokes.append([(ox + px * w, y0 + py * h) for px, py in st])
    return strokes, dict(letter_w=w, letter_h=h, total_w=total_w)


def word_knots_local(word, z_offset=0.0):
    """Timed pen-tip reference in the paper frame.

    Returns (knots, info): knots = list of (t, np.array([x, y, z])) with z=0 at
    'tip touching the paper'; z_offset shifts the whole thing up (dry run).
    """
    strokes, info = word_strokes(word)
    if not strokes:
        raise ValueError("word contains no drawable strokes")

    zo = z_offset
    knots = []
    t = 0.0

    def add(p, speed):
        nonlocal t
        p = np.asarray(p, dtype=float)
        if knots:
            d = np.linalg.norm(p - knots[-1][1])
            t += max(d / speed, 0.05)
        knots.append((t, p))

    def dwell():
        nonlocal t
        t += DWELL
        knots.append((t, knots[-1][1].copy()))

    first = strokes[0][0]
    add([first[0], first[1], HOVER_Z + zo], TRAVEL_SPEED)   # t=0 start pose
    add([first[0], first[1], zo], LIFT_SPEED)               # pen down
    dwell()                                                 # settle before inking

    for k, st in enumerate(strokes):
        if k > 0:
            prev_end = knots[-1][1]
            sx, sy = st[0]
            add([prev_end[0], prev_end[1], HOP_Z + zo], LIFT_SPEED)
            dwell()                                         # clear the paper fully
            add([sx, sy, HOP_Z + zo], TRAVEL_SPEED)
            add([sx, sy, zo], LIFT_SPEED)
            dwell()                                         # settle before inking
        for px, py in st:
            add([px, py, zo], DRAW_SPEED)

    end = knots[-1][1]
    add([end[0], end[1], HOVER_Z + zo], LIFT_SPEED)         # pen up, done

    info["duration_s"] = t
    info["n_strokes"] = len(strokes)
    return knots, info


def word_knots_world(word, z_offset=0.0):
    """Same, but in MuJoCo WORLD coordinates (for the IK planner / sim)."""
    knots, info = word_knots_local(word, z_offset)
    world = [(t, np.array([PAPER_CX + p[0], PAPER_CY + p[1],
                           PAPER_TOP_Z + TIP_R + p[2]])) for t, p in knots]
    return world, info


def ref_at(knots, t):
    """Linear interpolation of the (t, xyz) knots."""
    if t <= knots[0][0]:
        return knots[0][1]
    for (ta, pa), (tb, pb) in zip(knots[:-1], knots[1:]):
        if t <= tb:
            a = (t - ta) / (tb - ta)
            return (1 - a) * pa + a * pb
    return knots[-1][1]


if __name__ == "__main__":
    import sys
    w = sys.argv[1] if len(sys.argv) > 1 else "HELLO"
    knots, info = word_knots_local(w)
    print(f"'{w}': {info['n_strokes']} strokes, {info['duration_s']:.1f} s, "
          f"letters {info['letter_w']*1000:.0f} x {info['letter_h']*1000:.0f} mm, "
          f"width {info['total_w']*1000:.0f} mm")
