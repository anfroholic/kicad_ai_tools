#!/usr/bin/env python3
"""Place a locked ground via next to every SMD ground pad that lacks one.

Run with KiCad's bundled Python (it needs the pcbnew module), BEFORE routing:

    python gnd_via_place.py BOARD.kicad_pcb [--dry-run] [-o OUT.kicad_pcb]
        [--max-gap 1.0] [--cap-gap 0.5] [--min-gap 0.2] [--net-pattern GND]
        [--spoke-reach 0.2] [--via-size 0.6] [--via-drill 0.3] [--ignore REF[:PAD]]

This implements "Ground via at every ground pad" in the repo CLAUDE.md:

- A pad already passes when a same-net via or plated through-hole pad passes
  tools/gnd_via_check.py's test (the same functions are used): for a pad joined
  to its pour by a thermal relief, the via must sit ON one of the relief's
  spokes, its edge no further out than the thermal gap + --spoke-reach mm, so
  the spoke runs straight from the pad into the via; for a pad with no spokes
  (solid connection), its copper edge within --max-gap mm of the pad edge
  (--cap-gap for 2-pad C* parts).
- Otherwise a 0.6/0.3 mm F.Cu-B.Cu via on the pad's net is placed with its edge
  between --min-gap and that limit from the pad edge, centred on a spoke where
  it can be. One via may serve several pads (adjacent ground pins of one part,
  or a neighbouring part's ground pad) if it passes for each.
- Each candidate is checked against all copper on both layers (pads, tracks,
  vias, copper graphics) using the largest net-class clearance in the
  .kicad_pro, hole-to-hole spacing, the board edge (copper-to-edge clearance),
  and rule areas that forbid vias. Same-net pads keep --min-gap of solder-mask
  web.
- Among legal spots it prefers: closer to the pad, away from other-net copper
  (keeps routing channels open), pointing away from the footprint centre (the
  side away from signal fan-out), and outside other parts' courtyards.
- Placed vias are locked, so the Specctra DSN export marks them fixed and
  Freerouting routes around them.

--stitch (AFTER routing) does a different job: it refills the zones in memory
with island removal off, finds ground-pour pieces that routing cut off from
the main ground (including islands KiCad would delete), and places one locked
via per piece where it overlaps the main ground on the other layer, deep enough
inside both fills to clear other-net copper. Refill and re-run DRC afterwards.
tools/route_board.py runs both modes in the right order.

Pads listed in gnd_via_ignore.txt next to the board (`REF` or `REF:PAD`) are
skipped, as in the checker.

Re-running is safe: pads that already pass get nothing new.

Exit code: 0 = every pad has a via, 1 = some pads had no legal spot (listed;
move parts or flag for a human), 2 = the board failed to load.
"""
import argparse
import json
import math
import os
import re
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gnd_via_check import ground_zones, on_spoke, read_ignores, spoke_rule, via_serves  # noqa: E402

MM = 1e6  # nm per mm
STEP = 0.05  # candidate grid, mm


# ---------------------------------------------------------------- geometry
def _pt(v):
    return (v.x / MM, v.y / MM)


def _poly_from_set(ps):
    """List of closed point rings (mm) from a SHAPE_POLY_SET (outlines and holes)."""
    rings = []
    for i in range(ps.OutlineCount()):
        rings.append(_ring(ps.Outline(i)))
        for j in range(ps.HoleCount(i)):
            rings.append(_ring(ps.Hole(i, j)))
    return [r for r in rings if len(r) >= 2]


def _ring(chain):
    return [_pt(chain.CPoint(k)) for k in range(chain.PointCount())]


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


def _edge_dist(px, py, ring):
    n = len(ring)
    return min(_seg_dist(px, py, *ring[k], *ring[(k + 1) % n]) for k in range(n))


class Shape:
    """Copper (or hole) obstacle: a polygon, a polyline with width, or a circle."""

    def __init__(self, kind, data, net, bbox, hole=False):
        self.kind, self.data, self.net, self.bbox, self.hole = kind, data, net, bbox, hole

    def dist(self, px, py):
        """Distance from point to the shape's edge; negative/zero when inside."""
        if self.kind == "circle":
            cx, cy, r = self.data
            return math.hypot(px - cx, py - cy) - r
        if self.kind == "poly":
            d = min(_edge_dist(px, py, r) for r in self.data)
            return -d if _inside(px, py, self.data[0]) else d
        # "seg": ((ax, ay, bx, by), half_width)
        (ax, ay, bx, by), hw = self.data
        return _seg_dist(px, py, ax, ay, bx, by) - hw

    def near(self, px, py, reach):
        x0, y0, x1, y1 = self.bbox
        return x0 - reach <= px <= x1 + reach and y0 - reach <= py <= y1 + reach


def _bbox(points):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return (min(xs), min(ys), max(xs), max(ys))


def pad_polygon(pad, layer):
    ps = pcbnew.SHAPE_POLY_SET()
    pad.TransformShapeToPolygon(ps, layer, 0, int(0.01 * MM), pcbnew.ERROR_OUTSIDE)
    return _poly_from_set(ps)


def pad_layer(pad):
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        if pad.IsOnLayer(layer) and pad.FlashLayer(layer):
            return layer
    return pcbnew.F_Cu


# ---------------------------------------------------------------- rules
def max_clearance(board_path, board):
    """Largest net-class clearance in the project (conservative for every net pair)."""
    clr = board.GetDesignSettings().m_MinClearance / MM
    pro = os.path.splitext(board_path)[0] + ".kicad_pro"
    if os.path.exists(pro):
        try:
            j = json.load(open(pro, encoding="utf-8"))
            for c in j.get("net_settings", {}).get("classes", []):
                clr = max(clr, float(c.get("clearance", 0) or 0))
        except (ValueError, OSError):
            pass
    if os.path.exists(os.path.splitext(board_path)[0] + ".kicad_dru"):
        print("note: a .kicad_dru exists; custom rules are not read, so run DRC after placing", file=sys.stderr)
    return max(clr, 0.1)


# ---------------------------------------------------------------- main work
def collect(board):
    """Obstacles on copper (both layers), holes, existing same-net via circles."""
    copper, holes = [], []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            attr = pad.GetAttribute()
            net = pad.GetNetname()
            layers = [l for l in (pcbnew.F_Cu, pcbnew.B_Cu) if pad.IsOnLayer(l) and pad.FlashLayer(l)]
            for layer in layers:
                rings = pad_polygon(pad, layer)
                if rings:
                    copper.append(Shape("poly", rings, net, _bbox(rings[0])))
            if attr in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                ds = pad.GetDrillSize()
                x, y = _pt(pad.GetPosition())
                r = max(ds.x, ds.y) / MM / 2  # slots: conservative circle
                holes.append(Shape("circle", (x, y, r), net, (x - r, y - r, x + r, y + r), hole=True))
        for g in fp.GraphicalItems():
            if g.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu):
                bb = g.GetBoundingBox()
                x0, y0 = _pt(bb.GetOrigin())
                x1, y1 = x0 + bb.GetWidth() / MM, y0 + bb.GetHeight() / MM
                ring = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                copper.append(Shape("poly", [ring], "", (x0, y0, x1, y1)))
    for d in board.GetDrawings():
        if d.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu):
            bb = d.GetBoundingBox()
            x0, y0 = _pt(bb.GetOrigin())
            x1, y1 = x0 + bb.GetWidth() / MM, y0 + bb.GetHeight() / MM
            ring = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            copper.append(Shape("poly", [ring], "", (x0, y0, x1, y1)))
    vias = []
    for t in board.Tracks():
        net = t.GetNetname()
        cls = t.GetClass()
        if cls == "PCB_VIA":
            x, y = _pt(t.GetPosition())
            r = t.GetWidth(pcbnew.F_Cu) / MM / 2 if _takes_layer(t) else t.GetWidth() / MM / 2
            hr = t.GetDrillValue() / MM / 2
            copper.append(Shape("circle", (x, y, r), net, (x - r, y - r, x + r, y + r)))
            holes.append(Shape("circle", (x, y, hr), net, (x - hr, y - hr, x + hr, y + hr), hole=True))
            vias.append((x, y, r, net))
        else:
            hw = t.GetWidth() / MM / 2
            pts = [_pt(t.GetStart()), _pt(t.GetEnd())]
            if cls == "PCB_ARC":
                pts = [_pt(t.GetStart()), _pt(t.GetMid()), _pt(t.GetEnd())]
                hw += 0.02  # chord approximation margin
            for a, b in zip(pts, pts[1:]):
                bb = (min(a[0], b[0]) - hw, min(a[1], b[1]) - hw, max(a[0], b[0]) + hw, max(a[1], b[1]) + hw)
                copper.append(Shape("seg", ((a[0], a[1], b[0], b[1]), hw), net, bb))
    return copper, holes, vias


def _takes_layer(via):
    try:
        via.GetWidth(pcbnew.F_Cu)
        return True
    except TypeError:
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("board", help=".kicad_pcb file")
    ap.add_argument("-o", "--output", help="write here instead of in place")
    ap.add_argument("--dry-run", action="store_true", help="report only, write nothing")
    ap.add_argument("--max-gap", type=float, default=1.0, help="via edge to pad edge, mm (default 1.0)")
    ap.add_argument("--cap-gap", type=float, default=0.5, help="same, for 2-pad C* parts (default 0.5)")
    ap.add_argument("--min-gap", type=float, default=0.2, help="min via edge to any same-net pad edge, mm (default 0.2)")
    ap.add_argument("--spoke-reach", type=float, default=0.2,
                    help="thermal pads: via edge may sit this far past the thermal gap, mm (default 0.2)")
    ap.add_argument("--net-pattern", default="GND", help="regex for ground net names (default GND)")
    ap.add_argument("--via-size", type=float, default=0.6, help="via pad diameter, mm (default 0.6)")
    ap.add_argument("--via-drill", type=float, default=0.3, help="via drill, mm (default 0.3)")
    ap.add_argument("--ignore", action="append", default=[], help="REF or REF:PAD to skip (repeatable)")
    ap.add_argument("--stitch", action="store_true",
                    help="AFTER routing: join ground-pour pieces that are cut off from the main ground "
                         "(including islands KiCad would delete) with a via where they overlap it on "
                         "the other layer")
    ap.add_argument("--min-island", type=float, default=1.0,
                    help="--stitch: smallest island worth a via, mm2 (default 1.0)")
    args = ap.parse_args()

    try:
        board = pcbnew.LoadBoard(args.board)
    except Exception as e:  # noqa: BLE001
        print(f"{args.board}: failed to load ({e})", file=sys.stderr)
        return 2

    ds = board.GetDesignSettings()
    clr = max_clearance(args.board, board)
    edge_clr = max(ds.m_CopperEdgeClearance / MM, clr)
    h2h = ds.m_HoleToHoleMin / MM
    hole_clr = max(ds.m_HoleClearance / MM, clr)
    vr, hr = args.via_size / 2, args.via_drill / 2
    net_re = re.compile(args.net_pattern, re.I)
    ignores = read_ignores(args.board, args.ignore)

    copper, holes, vias = collect(board)
    gzones = ground_zones(board, net_re)
    # Plated holes on a ground net count as vias (same as the checker).
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH and net_re.search(pad.GetNetname()):
                x, y = _pt(pad.GetPosition())
                s = pad.GetSize(pcbnew.F_Cu) if _takes_layer_size(pad) else pad.GetSize()
                vias.append((x, y, min(s.x, s.y) / MM / 2, pad.GetNetname()))

    outline = pcbnew.SHAPE_POLY_SET()
    board.GetBoardPolygonOutlines(outline, False)
    edge_rings = _poly_from_set(outline)

    rule_areas = []
    zones = list(board.Zones())
    for fp in board.GetFootprints():
        zones += list(fp.Zones())
    for z in zones:
        if z.GetIsRuleArea() and z.GetDoNotAllowVias():
            rule_areas.append(z.Outline())

    courtyards = {}
    for fp in board.GetFootprints():
        courtyards[fp.GetReference()] = [fp.GetCourtyard(pcbnew.F_CrtYd), fp.GetCourtyard(pcbnew.B_CrtYd)]

    # ---- the ground pads to serve
    pads = []  # dicts
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        is_cap = re.match(r"C\d", ref) is not None and fp.GetPadCount() == 2
        centers = [_pt(p.GetPosition()) for p in fp.Pads()]
        fcx = sum(c[0] for c in centers) / max(len(centers), 1)
        fcy = sum(c[1] for c in centers) / max(len(centers), 1)
        for pad in fp.Pads():
            if pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                continue
            net = pad.GetNetname()
            if not net_re.search(net):
                continue
            if ref in ignores or f"{ref}:{pad.GetNumber()}" in ignores:
                continue
            bb = pad.GetBoundingBox()
            x0, y0 = bb.GetX() / MM, bb.GetY() / MM
            box = (x0, y0, x0 + bb.GetWidth() / MM, y0 + bb.GetHeight() / MM)
            px, py = _pt(pad.GetPosition())
            ox, oy = px - fcx, py - fcy
            on = math.hypot(ox, oy)
            rule = spoke_rule(pad, gzones, args.spoke_reach)
            near = args.cap_gap if is_cap else args.max_gap
            pads.append(dict(ref=ref, num=pad.GetNumber(), net=net, box=box, pos=(px, py),
                             near=near, rule=rule, gap=rule["limit"] if rule else near,
                             rings=pad_polygon(pad, pad_layer(pad)),
                             out=(ox / on, oy / on) if on > 0.05 else None,
                             netcode=pad.GetNetCode()))

    def box_gap(p, vx, vy, r):
        x0, y0, x1, y1 = p["box"]
        return max(math.hypot(max(x0 - vx, 0, vx - x1), max(y0 - vy, 0, vy - y1)) - r, 0.0)

    def serves(p, vx, vy, r):
        return via_serves(p["rule"], p["near"], vx, vy, r, p["rings"])[0]

    def satisfied(p, vlist):
        return any(vn == p["net"] and box_gap(p, vx, vy, r) <= p["gap"] + 1e-9 and serves(p, vx, vy, r)
                   for vx, vy, r, vn in vlist)

    todo = [p for p in pads if not satisfied(p, vias)]
    already = len(pads) - len(todo)

    def legal(vx, vy, net, own_rings):
        """Hard checks. Returns (ok, crowd_penalty)."""
        reach = vr + max(clr, args.min_gap) + 1.0
        crowd = 0.0
        for s in copper:
            if not s.near(vx, vy, reach):
                continue
            d = s.dist(vx, vy) - vr
            if s.net == net:
                if s.kind == "poly" and d < args.min_gap - 1e-9:
                    return False, 0
                if s.kind == "circle" and d < clr - 1e-9:  # keep separate same-net vias apart
                    return False, 0
            else:
                if d < clr - 1e-9:
                    return False, 0
                slack = d - clr
                if slack < 0.5:
                    crowd += (0.5 - slack) / 0.5
        for h in holes:
            if not h.near(vx, vy, reach):
                continue
            cx, cy, r = h.data
            c = math.hypot(vx - cx, vy - cy)
            if c - r - hr < h2h - 1e-9:
                return False, 0
            if h.net != net and c - r - vr < hole_clr - 1e-9:
                return False, 0
        if not edge_rings or not _inside(vx, vy, edge_rings[0]):
            return False, 0
        if min(_edge_dist(vx, vy, r) for r in edge_rings) - vr < edge_clr - 1e-9:
            return False, 0
        for k, r in enumerate(edge_rings[1:]):  # cutouts
            if _inside(vx, vy, r):
                return False, 0
        v = pcbnew.VECTOR2I(int(vx * MM), int(vy * MM))
        for ra in rule_areas:
            if ra.Contains(v):
                return False, 0
        return True, crowd

    def courtyard_hit(vx, vy, own_ref):
        v = pcbnew.VECTOR2I(int(vx * MM), int(vy * MM))
        for ref, cys in courtyards.items():
            if ref == own_ref:
                continue
            for cy in cys:
                if cy.OutlineCount() and cy.Contains(v):
                    return True
        return False

    if args.stitch:
        return stitch(board, args, net_re, legal, vr, hr, copper, holes)

    # ---- candidates per pad (static obstacles only)
    for p in todo:
        x0, y0, x1, y1 = p["box"]
        m = p["gap"] + vr + STEP
        cands = []
        nx, ny = int((x1 - x0 + 2 * m) / STEP) + 1, int((y1 - y0 + 2 * m) / STEP) + 1
        for i in range(nx):
            vx = round(x0 - m + i * STEP, 4)
            for j in range(ny):
                vy = round(y0 - m + j * STEP, 4)
                if _inside(vx, vy, p["rings"][0]):
                    continue
                g = min(_edge_dist(vx, vy, r) for r in p["rings"]) - vr
                if g < args.min_gap - 1e-9 or g > p["gap"] + 1e-9:
                    continue
                if p["rule"] and not on_spoke(p["rule"], vx, vy):
                    continue
                ok, crowd = legal(vx, vy, p["net"], p["rings"])
                if not ok:
                    continue
                align = 0.0
                if p["out"]:
                    dx, dy = vx - p["pos"][0], vy - p["pos"][1]
                    dn = math.hypot(dx, dy) or 1.0
                    align = (1 - (dx * p["out"][0] + dy * p["out"][1]) / dn) / 2
                cost = g + crowd + 0.6 * align + (1.5 if courtyard_hit(vx, vy, p["ref"]) else 0.0)
                if p["rule"]:  # centred on the spoke beats grazing its side
                    cost += 2.0 * _spoke_offset(p["rule"], vx, vy)
                cands.append((cost, vx, vy))
        cands.sort()
        p["cands"] = cands

    # ---- greedy placement: most constrained pad first; reward shared vias
    placed, failed = [], []
    open_pads = list(todo)
    while open_pads:
        open_pads = [p for p in open_pads if not satisfied(p, vias)]
        if not open_pads:
            break

        def still_ok(vx, vy, net):
            for x, y, r, n in placed:
                c = math.hypot(vx - x, vy - y)
                if c - r - vr < clr - 1e-9 or c - 2 * hr < h2h - 1e-9:
                    return False
            return True

        for p in open_pads:
            p["live"] = [c for c in p["cands"] if still_ok(c[1], c[2], p["net"])]
        dead = [p for p in open_pads if not p["live"]]
        for p in dead:
            failed.append(p)
            open_pads.remove(p)
        if not open_pads:
            break
        p = min(open_pads, key=lambda q: len(q["live"]))
        best = None
        for cost, vx, vy in p["live"][:400]:
            cover = sum(1 for q in open_pads if q is not p and q["net"] == p["net"]
                        and box_gap(q, vx, vy, vr) <= q["gap"] and serves(q, vx, vy, vr))
            score = cost - 0.8 * cover
            if best is None or score < best[0]:
                best = (score, vx, vy)
        _, vx, vy = best
        placed.append((vx, vy, vr, p["net"]))
        vias.append((vx, vy, vr, p["net"]))
        copper.append(Shape("circle", (vx, vy, vr), p["net"], (vx - vr, vy - vr, vx + vr, vy + vr)))
        holes.append(Shape("circle", (vx, vy, hr), p["net"], (vx - hr, vy - hr, vx + hr, vy + hr), hole=True))
        p["via"] = (vx, vy)

    served = [p for p in todo if p not in failed]
    name = os.path.basename(args.board)
    print(f"{name}: {len(pads)} SMD ground pads checked, {already} already had a via, "
          f"{len(served)} served by {len(placed)} new vias, {len(failed)} with no legal spot")
    for p in sorted(served, key=lambda q: (q["ref"], q["num"])):
        tag = f"new via at ({p['via'][0]:.2f}, {p['via'][1]:.2f})" if "via" in p else "shares a new via"
        print(f"  {p['ref']}:{p['num']:<4} {p['net']:<8} {tag}")
    for p in sorted(failed, key=lambda q: (q["ref"], q["num"])):
        print(f"  NO ROOM  {p['ref']}:{p['num']:<4} {p['net']:<8} at ({p['pos'][0]:.2f}, {p['pos'][1]:.2f})"
              f" - move parts or flag for a human")

    if placed and not args.dry_run:
        _add_vias(board, placed, args)
        out = args.output or args.board
        board.Save(out)
        print(f"wrote {len(placed)} locked vias to {out}")
    return 1 if failed else 0


def _spoke_offset(rule, vx, vy):
    """Distance from the point to the nearest spoke centre line (outward side)."""
    cx, cy = rule["centre"]
    dx, dy = vx - cx, vy - cy
    return min((abs(dx * uy - dy * ux) for ux, uy in rule["dirs"] if dx * ux + dy * uy > 0), default=9.0)


def _add_vias(board, placed, args):
    for vx, vy, _, net in placed:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(pcbnew.VECTOR2I(int(round(vx * MM)), int(round(vy * MM))))
        # KiCad 10 SWIG doesn't expose VIATYPE; a new PCB_VIA defaults to THROUGH (4).
        if hasattr(pcbnew, "VIATYPE_THROUGH"):
            v.SetViaType(pcbnew.VIATYPE_THROUGH)
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        v.SetWidth(int(round(args.via_size * MM)))
        v.SetDrill(int(round(args.via_drill * MM)))
        v.SetNet(board.FindNet(net))
        v.SetLocked(True)
        board.Add(v)


def stitch(board, args, net_re, legal, vr, hr, copper, holes):
    """Join ground-pour pieces that are cut off from the main ground.

    The zones are refilled in memory with island removal off, so this also sees
    the islands KiCad would delete (pour fenced in by traces with no ground item
    inside). Fragments are grouped into clusters that are joined by same-net vias,
    plated holes, pads and tracks. For every cluster other than the largest, a via
    goes where one of its fragments overlaps a main-cluster fragment on the other
    layer: deep enough inside both fills that its copper sits wholly in the pour on
    both layers (so it clears other-net copper by the zone clearance), and after the
    same hole / edge / rule-area checks as pad vias. A via inside an island anchors
    it, so KiCad keeps it at the next refill.

    Islands smaller than --min-island mm2, or with no room for a via, are only
    reported (tools/pour_check.py lists them with the dams that fence them in);
    a cut-off cluster (one that holds a ground pad) with no spot is a failure.
    """
    from pour_check import refill, restore_island_modes  # noqa: E402

    saved = refill(board, net_re, keep_islands=True)
    layers = {pcbnew.F_Cu: "F", pcbnew.B_Cu: "B"}
    nets = sorted({z.GetNetname() for z in board.Zones()
                   if not z.GetIsRuleArea() and net_re.search(z.GetNetname() or "")})
    placed, failed, skipped = [], [], []
    for net in nets:
        frags = []  # (layer, polyset, area)
        for z in board.Zones():
            if z.GetIsRuleArea() or z.GetNetname() != net:
                continue
            for layer in layers:
                if not z.IsOnLayer(layer):
                    continue
                fl = z.GetFilledPolysList(layer)
                for i in range(fl.OutlineCount()):
                    sub = pcbnew.SHAPE_POLY_SET()
                    sub.AddOutline(fl.Outline(i))
                    for h in range(fl.HoleCount(i)):
                        sub.AddHole(fl.Hole(i, h))
                    frags.append((layer, sub, abs(fl.Outline(i).Area()) / MM / MM))
        if len(frags) < 2:
            continue
        parent = list(range(len(frags)))
        anchored = set()  # fragments touching a ground item (the rest are islands)

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def join(hits):
            anchored.update(hits)
            for h in hits[1:]:
                parent[find(h)] = find(hits[0])

        def touching(pos, r, on):
            return [i for i, (L, poly, _) in enumerate(frags) if L in on and poly.Collide(pos, r)]

        both = tuple(layers)
        for t in board.Tracks():
            if t.GetNetname() != net:
                continue
            if t.GetClass() == "PCB_VIA":
                join(touching(t.GetPosition(), t.GetWidth(pcbnew.F_Cu) // 2, both))
            else:
                on = (t.GetLayer(),)
                hits = touching(t.GetStart(), t.GetWidth() // 2, on) + touching(t.GetEnd(), t.GetWidth() // 2, on)
                join(hits)
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                if pad.GetNetname() != net:
                    continue
                on = tuple(L for L in layers if pad.IsOnLayer(L) and pad.FlashLayer(L))
                s = pad.GetSize(pcbnew.F_Cu)
                join(touching(pad.GetPosition(), min(s.x, s.y) // 2, on))
        for x, y, r, n in placed:  # vias placed earlier in this run
            if n == net:
                join(touching(pcbnew.VECTOR2I(int(x * MM), int(y * MM)), int(r * MM), both))

        clusters = {}
        for i in range(len(frags)):
            clusters.setdefault(find(i), []).append(i)
        main = max(clusters.values(), key=lambda c: sum(frags[i][2] for i in c))
        for c in sorted(clusters.values(), key=lambda c: -sum(frags[i][2] for i in c)):
            if c is main:
                continue
            island = not any(i in anchored for i in c)
            area = sum(frags[i][2] for i in c)
            if island and area < args.min_island:
                continue
            spot = None
            for i in sorted(c, key=lambda k: -frags[k][2]):
                Li, Pi, _ = frags[i]
                for m in sorted(main, key=lambda k: -frags[k][2]):
                    Lm, Pm, _ = frags[m]
                    if Lm == Li or not Pi.BBox().Intersects(Pm.BBox()):
                        continue
                    for extra in (0.5, 0.3, 0.15, 0.05):
                        a = pcbnew.SHAPE_POLY_SET(Pi)
                        b = pcbnew.SHAPE_POLY_SET(Pm)
                        d = int((vr + extra) * MM)
                        a.Deflate(d, pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, 5000)
                        b.Deflate(d, pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, 5000)
                        a.BooleanIntersection(b)
                        if a.OutlineCount() == 0:
                            continue
                        bb = a.BBox()
                        x0, y0 = bb.GetX() / MM, bb.GetY() / MM
                        cx, cy = x0 + bb.GetWidth() / MM / 2, y0 + bb.GetHeight() / MM / 2
                        pts = []
                        # small regions (a small island) need a fine grid or it misses them
                        g = 0.1 if min(bb.GetWidth(), bb.GetHeight()) / MM > 0.6 else 0.02
                        nx = int(bb.GetWidth() / MM / g) + 1
                        ny = int(bb.GetHeight() / MM / g) + 1
                        for ix in range(nx):
                            for iy in range(ny):
                                px, py = round(x0 + ix * g, 4), round(y0 + iy * g, 4)
                                if a.Contains(pcbnew.VECTOR2I(int(px * MM), int(py * MM))):
                                    pts.append((math.hypot(px - cx, py - cy), px, py))
                        for k in range(a.OutlineCount()):  # and the region's own corners
                            ch = a.Outline(k)
                            for q in range(ch.PointCount()):
                                px, py = ch.CPoint(q).x / MM, ch.CPoint(q).y / MM
                                pts.append((math.hypot(px - cx, py - cy) + 1.0, px, py))
                        for _, px, py in sorted(pts):
                            ok, _ = legal(px, py, net, None)
                            if ok:
                                spot = (px, py)
                                break
                        if spot:
                            break
                    if spot:
                        break
                if spot:
                    break
            if spot:
                px, py = spot
                placed.append((px, py, vr, net))
                copper.append(Shape("circle", (px, py, vr), net, (px - vr, py - vr, px + vr, py + vr)))
                holes.append(Shape("circle", (px, py, hr), net, (px - hr, py - hr, px + hr, py + hr), hole=True))
                for i in c:
                    parent[find(i)] = find(main[0])
                what = "island" if island else "cut-off cluster"
                print(f"  {net}: stitched a {area:.1f} mm2 {what} with a via at ({px:.2f}, {py:.2f})")
            else:
                bb = frags[c[0]][1].BBox()
                where = f"near ({(bb.GetX() + bb.GetWidth() / 2) / MM:.1f}, {(bb.GetY() + bb.GetHeight() / 2) / MM:.1f})"
                if island:
                    skipped.append(net)
                    print(f"  no room  {net}: {area:.1f} mm2 island {where} - no legal via spot "
                          f"(KiCad deletes it; see tools/pour_check.py for the dams around it)")
                else:
                    failed.append(net)
                    print(f"  NO SPOT  {net}: cut-off cluster {where} has no overlap with the main ground "
                          f"on the other layer - flag for a human")
    name = os.path.basename(args.board)
    print(f"{name}: stitch placed {len(placed)} vias, {len(failed)} cut-off clusters with no spot, "
          f"{len(skipped)} islands with no room")
    restore_island_modes(saved)
    if placed and not args.dry_run:
        _add_vias(board, placed, args)
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
        out = args.output or args.board
        board.Save(out)
        print(f"wrote {len(placed)} locked stitching vias to {out} (refill zones and re-run DRC)")
    return 1 if failed else 0


def _takes_layer_size(pad):
    try:
        pad.GetSize(pcbnew.F_Cu)
        return True
    except TypeError:
        return False


if __name__ == "__main__":
    sys.exit(main())
