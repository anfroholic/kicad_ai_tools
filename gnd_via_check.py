#!/usr/bin/env python3
"""Check that every SMD ground pad on a KiCad board has a ground via next to it.

Run with KiCad's bundled Python (it needs the pcbnew module):

    python gnd_via_check.py BOARD.kicad_pcb [BOARD2.kicad_pcb ...]
        [--max-gap 1.0] [--cap-gap 0.5] [--spoke-reach 0.2] [--net-pattern GND]
        [--ignore U1:5] [--ignore J3]

A pad that joins its ground pour through a thermal relief passes only when a
via on the SAME net sits on one of the relief's spokes: the via centre within
half the spoke width of the spoke's centre line, on the outward side, with its
copper edge no further from the pad edge than the thermal gap plus
--spoke-reach mm. The spoke then runs straight from the pad into the via.
Spoke directions, gap and width come from the pad, its footprint and the ground
zone, as KiCad resolves them (custom .kicad_dru rules are not read).

A pad with no spokes (solid zone connection, or no ground zone on its layer)
passes when a same-net via has its copper edge within --max-gap mm of the pad's
edge (--cap-gap for 2-pad capacitors, refs C*). A via that overlaps the pad
passes either way. Several pads may share one via if it passes for each. Plated
through-hole pads on the same net (THT pins, thermal vias inside a footprint)
count as vias, and are not checked themselves.

Permanent exceptions go in `gnd_via_ignore.txt` next to the board, one
`REF` or `REF:PAD` per line (`#` starts a comment). Give a reason in the comment.

Exit code: 0 = all pads pass, 1 = some pads lack a via, 2 = a board failed to load.
"""
import argparse
import math
import os
import re
import sys

import pcbnew


def _balanced(text, start):
    """Return the s-expression that opens at text[start] == '('."""
    depth, i, in_str = 0, start, False
    while i < len(text):
        c = text[i]
        if in_str:
            if c == "\\":
                i += 1
            elif c == '"':
                in_str = False
        elif c == '"':
            in_str = True
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
        i += 1
    return text[start:]


def read_vias(path, code_to_name):
    """Parse vias from the file text (BOARD.GetTracks() is unreliable in some SWIG builds)."""
    text = open(path, encoding="utf-8").read()
    vias = []
    for m in re.finditer(r"\(via\b", text):
        expr = _balanced(text, m.start())
        at = re.search(r"\(at ([-\d.]+) ([-\d.]+)\)", expr)
        size = re.search(r"\(size ([\d.]+)\)", expr)
        net = re.search(r'\(net (?:"((?:[^"\\]|\\.)*)"|(\d+))', expr)
        if not (at and size and net):
            continue
        name = net.group(1) if net.group(1) is not None else code_to_name.get(int(net.group(2)), "")
        vias.append((float(at.group(1)), float(at.group(2)), float(size.group(1)) / 2, name))
    return vias


def read_ignores(path, extra):
    ignores = set(extra)
    f = os.path.join(os.path.dirname(os.path.abspath(path)), "gnd_via_ignore.txt")
    if os.path.exists(f):
        for line in open(f, encoding="utf-8"):
            line = line.split("#", 1)[0].strip()
            if line:
                ignores.add(line)
    return ignores


# ---------------------------------------------------------------- pad geometry
def pad_layer(pad):
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        if pad.IsOnLayer(layer) and pad.FlashLayer(layer):
            return layer
    return pcbnew.F_Cu


def pad_rings(pad, layer):
    """Closed point rings (mm) of the pad's copper outline on layer."""
    ps = pcbnew.SHAPE_POLY_SET()
    pad.TransformShapeToPolygon(ps, layer, 0, int(0.01 * 1e6), pcbnew.ERROR_OUTSIDE)
    rings = []
    for i in range(ps.OutlineCount()):
        ch = ps.Outline(i)
        rings.append([(ch.CPoint(k).x / 1e6, ch.CPoint(k).y / 1e6) for k in range(ch.PointCount())])
    return [r for r in rings if len(r) >= 2]


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _inside(px, py, ring):
    c = False
    n = len(ring)
    for k in range(n):
        ax, ay = ring[k]
        bx, by = ring[(k + 1) % n]
        if (ay > py) != (by > py) and px < (bx - ax) * (py - ay) / (by - ay) + ax:
            c = not c
    return c


def ring_gap(px, py, r, rings):
    """Copper-edge gap (mm) from a circle (centre px, py, radius r) to the pad
    outline; 0 when they touch or overlap."""
    if any(_inside(px, py, ring) for ring in rings):
        return 0.0
    d = min(_seg_dist(px, py, *ring[k], *ring[(k + 1) % len(ring)])
            for ring in rings for k in range(len(ring)))
    return max(d - r, 0.0)


# ---------------------------------------------------------------- thermal spokes
def ground_zones(board, net_re):
    """[(zone, layer)] for every filled ground zone."""
    out = []
    for z in board.Zones():
        if z.GetIsRuleArea() or not net_re.search(z.GetNetname() or ""):
            continue
        for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
            if z.IsOnLayer(layer):
                out.append((z, layer))
    return out


def spoke_rule(pad, zones, spoke_reach):
    """How this pad joins its ground pour.

    Returns None when it has no thermal spokes (solid connection, no connection,
    or no zone of its net on its layer). Otherwise a dict: centre (mm), dirs
    (unit vectors, KiCad's y-down frame), half (half the spoke width, mm), gap
    (thermal gap, mm) and limit (largest via-edge to pad-edge gap that still
    counts as "on the spoke": gap + spoke_reach)."""
    layer = pad_layer(pad)
    pos = pad.GetPosition()
    zone = None
    for z, L in sorted(zones, key=lambda zl: -zl[0].GetAssignedPriority()):
        if L == layer and z.GetNetname() == pad.GetNetname() and z.Outline().Contains(pos):
            zone = z
            break
    if zone is None:
        return None
    conn = pad.GetLocalZoneConnection()
    if conn == pcbnew.ZONE_CONNECTION_INHERITED:
        conn = pad.GetParentFootprint().GetLocalZoneConnection()
    if conn == pcbnew.ZONE_CONNECTION_INHERITED:
        conn = zone.GetPadConnection()
    if conn != pcbnew.ZONE_CONNECTION_THERMAL:
        return None
    gap = pad.GetLocalThermalGapOverride()
    gap = zone.GetThermalReliefGap() if gap is None else gap
    width = pad.GetLocalThermalSpokeWidthOverride()
    width = zone.GetThermalReliefSpokeWidth() if width is None else width
    base = pad.GetThermalSpokeAngle().AsDegrees() + pad.GetOrientation().AsDegrees()
    dirs = []
    for k in range(4):
        a = math.radians(base + 90 * k)
        dirs.append((math.cos(a), -math.sin(a)))  # KiCad angles are CCW on a y-down board
    c = pad.ShapePos(layer)
    return dict(centre=(c.x / 1e6, c.y / 1e6), dirs=dirs, half=width / 1e6 / 2,
                gap=gap / 1e6, limit=gap / 1e6 + spoke_reach)


def on_spoke(rule, vx, vy):
    """True when the point (a via centre) lies on one of the rule's spokes, on the
    outward side, within half a spoke width of its centre line."""
    cx, cy = rule["centre"]
    dx, dy = vx - cx, vy - cy
    for ux, uy in rule["dirs"]:
        if dx * ux + dy * uy > 0 and abs(dx * uy - dy * ux) <= rule["half"] + 1e-6:
            return True
    return False


def via_serves(rule, near_limit, vx, vy, vr, rings):
    """Does a same-net via (centre vx, vy, radius vr) serve the pad? Returns
    (ok, gap): gap is its copper-edge distance to the pad outline."""
    g = ring_gap(vx, vy, vr, rings)
    if g <= 1e-9:
        return True, 0.0
    if rule is None:
        return g <= near_limit + 1e-9, g
    return (g <= rule["limit"] + 1e-9 and on_spoke(rule, vx, vy)), g


def check(path, args):
    board = pcbnew.LoadBoard(path)
    code_to_name = {n.GetNetCode(): n.GetNetname() for n in board.GetNetsByName().values()}
    vias = read_vias(path, code_to_name)
    ignores = read_ignores(path, args.ignore)
    net_re = re.compile(args.net_pattern, re.I)
    zones = ground_zones(board, net_re)

    # Plated through-hole pads (thermal vias in a footprint, THT pins, via pads built
    # into a footprint) reach both layers, so they count as vias.
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH and net_re.search(pad.GetNetname()):
                pos, size = pad.GetPosition(), pad.GetSize(pcbnew.F_Cu)
                vias.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y),
                             pcbnew.ToMM(min(size.x, size.y)) / 2, pad.GetNetname()))

    total = ignored = spoked = 0
    failures = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        is_cap = re.match(r"C\d", ref) is not None and fp.GetPadCount() == 2
        near_limit = args.cap_gap if is_cap else args.max_gap
        for pad in fp.Pads():
            if pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                continue
            net = pad.GetNetname()
            if not net_re.search(net):
                continue
            total += 1
            if ref in ignores or f"{ref}:{pad.GetNumber()}" in ignores:
                ignored += 1
                continue
            rule = spoke_rule(pad, zones, args.spoke_reach)
            spoked += rule is not None
            rings = pad_rings(pad, pad_layer(pad))
            best, best_any = math.inf, math.inf
            for vx, vy, vr, vnet in vias:
                if vnet != net:
                    continue
                ok, g = via_serves(rule, near_limit, vx, vy, vr, rings)
                best_any = min(best_any, g)
                if ok:
                    best = 0
                    break
            if best:
                c = pad.GetPosition()
                limit = rule["limit"] if rule else near_limit
                failures.append((ref, pad.GetNumber(), net, c.x / 1e6, c.y / 1e6, best_any, limit,
                                 rule is not None))

    name = os.path.basename(path)
    print(f"{name}: {total} SMD ground pads, {total - ignored - len(failures)} pass, "
          f"{len(failures)} missing a via, {ignored} ignored ({spoked} use thermal spokes)")
    for ref, num, net, cx, cy, best, limit, spoke in sorted(failures):
        near = "no via on this net" if best == math.inf else f"nearest via {best:.2f} mm"
        want = f"on a spoke, within {limit:.2f} mm" if spoke else f"within {limit} mm"
        print(f"  {ref}:{num:<4} {net:<10} at ({cx:.2f}, {cy:.2f})  {near} (needs a via {want})")
    return len(failures)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("boards", nargs="+", help=".kicad_pcb files")
    ap.add_argument("--max-gap", type=float, default=1.0, help="via edge to pad edge, mm (default 1.0)")
    ap.add_argument("--cap-gap", type=float, default=0.5, help="same, for 2-pad C* parts (default 0.5)")
    ap.add_argument("--spoke-reach", type=float, default=0.2,
                    help="thermal pads: via edge may sit this far past the thermal gap, mm (default 0.2)")
    ap.add_argument("--net-pattern", default="GND", help="regex for ground net names (default GND)")
    ap.add_argument("--ignore", action="append", default=[], help="REF or REF:PAD to skip (repeatable)")
    args = ap.parse_args()

    missing = 0
    for path in args.boards:
        try:
            missing += check(path, args)
        except Exception as e:  # noqa: BLE001 - a board that won't load stops the run
            print(f"{path}: failed to load ({e})", file=sys.stderr)
            return 2
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
