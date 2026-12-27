#!/usr/bin/env python3
"""Generate the occupancy grid from the world file.

    python3 src/wnav_bringup/maps/make_map.py            # writes arena.pgm and arena.yaml
    python3 src/wnav_bringup/maps/make_map.py --check    # writes nothing, fails if the files differ

The map is not drawn by hand and it is not a second copy of the arena: it is read out of
`worlds/arena.wbt`, so a pillar that is moved in the world and not regenerated here is a diff. That
is the point of the generator - a hand-drawn map and a world drift apart silently, and the failure
looks like a navigation bug.

What is read: every top-level Solid (the four walls and the two pillars) and its `boundingObject`,
which is either a Box or a Cylinder. Nested Solids belong to the robot and are skipped, as is the
Robot node itself. A cell is occupied when its centre is inside one of those footprints.
"""
import argparse
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = os.path.join(HERE, "..", "worlds", "arena.wbt")

RESOLUTION = 0.05     # m per cell
MARGIN = 0.0          # the walls are the edge of the map: no free cells outside them
FREE, OCCUPIED = 254, 0


def top_level_solids(path):
    """Every top-level Solid in the world, as (name, translation, footprint)."""
    text = open(path).read()
    # Strip comments and the WorldInfo/Viewpoint/... blocks that carry no geometry.
    lines = text.splitlines()
    solids = []
    depth = 0
    current = None          # (name, depth at which its block opened)
    body = []
    for line in lines:
        stripped = line.strip()
        if current is None:
            m = re.match(r'DEF\s+(\w+)\s+(Solid|Robot)\s*\{', stripped)
            if m and depth == 0:
                current = (m.group(1), m.group(2), depth)
                body = []
            depth += stripped.count("{") - stripped.count("}")
            continue
        # Inside a top-level DEF block.
        body.append(stripped)
        depth += stripped.count("{") - stripped.count("}")
        if depth == current[2]:
            name, kind, _ = current
            if kind == "Solid":
                solids.append((name, "\n".join(body)))
            current = None
    return solids


def footprint(name, body):
    t = re.search(r'translation\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)', body)
    if not t:
        raise SystemExit("%s has no translation" % name)
    x, y = float(t.group(1)), float(t.group(2))
    box = re.search(r'boundingObject\s+Box\s*\{\s*size\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)', body)
    if box:
        return ("box", x, y, float(box.group(1)), float(box.group(2)))
    cyl = re.search(r'boundingObject\s+Cylinder\s*\{\s*radius\s+(-?[\d.]+)\s+height\s+(-?[\d.]+)', body)
    if cyl:
        return ("cylinder", x, y, float(cyl.group(1)), 0.0)
    raise SystemExit("%s has a boundingObject this generator does not read" % name)


def build(world_path):
    shapes = [footprint(name, body) for name, body in top_level_solids(world_path)]
    if not shapes:
        raise SystemExit("no top-level Solid in %s: the world would produce an empty map" % world_path)

    def extent(s):
        if s[0] == "box":
            return (s[1] - s[3] / 2, s[1] + s[3] / 2, s[2] - s[4] / 2, s[2] + s[4] / 2)
        return (s[1] - s[3], s[1] + s[3], s[2] - s[3], s[2] + s[3])

    boxes = [extent(s) for s in shapes]
    x0 = min(b[0] for b in boxes) - MARGIN
    x1 = max(b[1] for b in boxes) + MARGIN
    y0 = min(b[2] for b in boxes) - MARGIN
    y1 = max(b[3] for b in boxes) + MARGIN
    w = int(round((x1 - x0) / RESOLUTION))
    h = int(round((y1 - y0) / RESOLUTION))

    pixels = bytearray([FREE]) * (w * h)
    for row in range(h):
        # Image row 0 is the top of the map, which is the highest y: map_server's convention.
        y = y1 - (row + 0.5) * RESOLUTION
        for col in range(w):
            x = x0 + (col + 0.5) * RESOLUTION
            for s in shapes:
                if s[0] == "box":
                    if abs(x - s[1]) <= s[3] / 2 and abs(y - s[2]) <= s[4] / 2:
                        pixels[row * w + col] = OCCUPIED
                        break
                else:
                    if (x - s[1]) ** 2 + (y - s[2]) ** 2 <= s[3] ** 2:
                        pixels[row * w + col] = OCCUPIED
                        break
    return w, h, x0, y0, bytes(pixels), shapes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true",
                    help="do not write; exit 1 if the committed map is not what the world produces")
    args = ap.parse_args()

    w, h, x0, y0, pixels, shapes = build(WORLD)
    pgm = b"P5\n%d %d\n255\n" % (w, h) + pixels
    yaml = ("image: arena.pgm\n"
            "mode: trinary\n"
            "resolution: %.2f\n"
            "origin: [%.2f, %.2f, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n" % (RESOLUTION, x0, y0))

    pgm_path = os.path.join(HERE, "arena.pgm")
    yaml_path = os.path.join(HERE, "arena.yaml")

    if args.check:
        bad = []
        if not os.path.exists(pgm_path) or open(pgm_path, "rb").read() != pgm:
            bad.append("arena.pgm")
        if not os.path.exists(yaml_path) or open(yaml_path).read() != yaml:
            bad.append("arena.yaml")
        if bad:
            print("the committed map is not what %s produces: %s" % (WORLD, ", ".join(bad)))
            print("run: python3 src/wnav_bringup/maps/make_map.py")
            return 1
        print("map matches the world: %dx%d cells at %.2f m, %d solids" % (w, h, RESOLUTION, len(shapes)))
        return 0

    open(pgm_path, "wb").write(pgm)
    open(yaml_path, "w").write(yaml)
    occupied = sum(1 for p in pixels if p == OCCUPIED)
    print("%s: %dx%d cells at %.2f m, origin (%.2f, %.2f), %d occupied of %d from %d solids"
          % (pgm_path, w, h, RESOLUTION, x0, y0, occupied, w * h, len(shapes)))
    for s in shapes:
        print("  %-6s at (%.2f, %.2f) %s" % (s[0], s[1], s[2],
                                             "%.2f x %.2f" % (s[3], s[4]) if s[0] == "box"
                                             else "r %.2f" % s[3]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
