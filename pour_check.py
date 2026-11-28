#!/usr/bin/env python3
"""Measure how far the ground pour reaches, and find what stops it.

Run with KiCad's bundled Python (it needs pcbnew):

    python tools/pour_check.py BOARD.kicad_pcb [--net-pattern GND] [--min-area 2.0]
        [--json OUT.json] [--quiet]

Read-only: the zones are refilled in memory, with island removal turned off so
the pieces KiCad would delete can be seen. Nothing is saved.

Ground pour can only pass between two pieces of other-net copper when the gap is
at least 2 x zone clearance + zone minimum width. A narrower gap is legal for DRC
but stops the pour, like a via placed beside a trace. This tool reports:

- reach: per layer, the ground fill that belongs to the main ground, as a
  share of the area that could hold pour at all (zone on the board, minus
  other-net copper grown by the zone clearance). Coverage of the whole zone
  is reported too.
- lost pieces: fill that is not part of the main ground. An "island" touches
  no ground pad, via or track, so KiCad deletes it (with island removal on). A
  "cut-off" piece touches some ground item but is not joined to the main ground.
  For each piece it says whether a 0.6 mm via would fit where it overlaps the
  main ground on the other layer (tools/gnd_via_place.py --stitch places those).
- dams: narrow copper-free gaps that separate two pieces of ground pour on the
  same layer. Each dam lists the two copper items forming it, the gap width,
  the gap the pour needs, and the area behind it. Opening the gap to the needed
  width would join the two pieces. "blocking" dams cut off a lost piece;
  "via-joined" dams separate pieces that are already joined through the other
  layer (the pour reaches, but by a detour). A dam is "fixable" when one side
  is an unlocked track or via (a re-route can move it); between two pads it
  is a placement matter. tools/route_board.py repairs fixable dams.

Exit code: 0 = no lost piece of --min-area mm2 or more, 1 = some (listed),
2 = the board failed to load.
"""
import argparse
import json
import math
import os
import re
import sys

import pcbnew

MM = 1e6
ERR = 5000  # polygon approximation error, nm
LAYERS = {pcbnew.F_Cu: "F.Cu", pcbnew.B_Cu: "B.Cu"}


# ------------------------------------------------------------------ helpers
def _copy(ps):
    return pcbnew.SHAPE_POLY_SET(ps)


def _area(ps):
    """Area in mm2 of a SHAPE_POLY_SET (outlines minus holes)."""
    a = 0.0
    for i in range(ps.OutlineCount()):
        a += abs(ps.Outline(i).Area())
        for h in range(ps.HoleCount(i)):
            a -= abs(ps.Hole(i, h).Area())
    return a / MM / MM


def _components(ps):
    out = []
    for i in range(ps.OutlineCount()):
        sub = pcbnew.SHAPE_POLY_SET()
        sub.AddOutline(ps.Outline(i))
        for h in range(ps.HoleCount(i)):
            sub.AddHole(ps.Hole(i, h))
        out.append(sub)
    return out


def _inflated(ps, mm):
    c = _copy(ps)
    c.Inflate(int(mm * MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, ERR)
    return c


def _overlaps(a, b):
    if not a.BBox().Intersects(b.BBox()):
        return False
    c = _copy(a)
    c.BooleanIntersection(b)
    return c.OutlineCount() > 0 and _area(c) > 1e-6


def _center(ps):
    bb = ps.BBox()
    return (bb.GetX() + bb.GetWidth() / 2) / MM, (bb.GetY() + bb.GetHeight() / 2) / MM


def _rings(ps):
    rings = []
    for i in range(ps.OutlineCount()):
        ch = ps.Outline(i)
        rings.append([(ch.CPoint(k).x / MM, ch.CPoint(k).y / MM) for k in range(ch.PointCount())])
    return rings


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _ring_dist(px, py, ring):
    n = len(ring)
    return min(_seg_dist(px, py, *ring[k], *ring[(k + 1) % n]) for k in range(n))


def _pair_gap(rings_a, rings_b, px, py, window=2.5):
    """Smallest distance between two copper items near (px, py). Exact for polygons:
    the closest approach of two disjoint polygons is at a vertex of one of them."""
    best = None
    for src, dst in ((rings_a, rings_b), (rings_b, rings_a)):
        for ring in src:
            for vx, vy in ring:
                if abs(vx - px) > window or abs(vy - py) > window:
                    continue
                d = min(_ring_dist(vx, vy, r) for r in dst)
                best = d if best is None else min(best, d)
    return best


def _nearest_on(rings, px, py):
    """Point on an item's outline nearest to (px, py)."""
    best = None
    for ring in rings:
        n = len(ring)
        for k in range(n):
            ax, ay = ring[k]
            bx, by = ring[(k + 1) % n]
            dx, dy = bx - ax, by - ay
            L = dx * dx + dy * dy
            t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
            qx, qy = ax + t * dx, ay + t * dy
            d = math.hypot(px - qx, py - qy)
            if best is None or d < best[0]:
                best = (d, qx, qy)
    return (best[1], best[2]) if best else (px, py)


def _xy(p):
    """A point that lies inside polygon set p (centre if inside, else a vertex-ish fallback)."""
    cx, cy = _center(p)
    if p.Contains(pcbnew.VECTOR2I(int(cx * MM), int(cy * MM))):
        return cx, cy
    # walk a small grid over the bbox, nearest to the centre first
    bb = p.BBox()
    x0, y0, w, h = bb.GetX() / MM, bb.GetY() / MM, bb.GetWidth() / MM, bb.GetHeight() / MM
    best = None
    n = 12
    for i in range(n + 1):
        for j in range(n + 1):
            x, y = x0 + w * i / n, y0 + h * j / n
            if p.Contains(pcbnew.VECTOR2I(int(x * MM), int(y * MM))):
                d = math.hypot(x - cx, y - cy)
                if best is None or d < best[0]:
                    best = (d, x, y)
    return (best[1], best[2]) if best else (cx, cy)


# ------------------------------------------------------------------ model
def ground_zones(board, net_re):
    return [z for z in board.Zones()
            if not z.GetIsRuleArea() and net_re.search(z.GetNetname() or "")]


def refill(board, net_re, keep_islands=True):
    """Refill all zones in memory; ground zones keep their islands so they can be seen.
    Returns [(zone, original island mode)] so a caller that saves can restore it."""
    saved = []
    for z in ground_zones(board, net_re):
        saved.append((z, z.GetIslandRemovalMode()))
        if keep_islands:
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    return saved


def restore_island_modes(saved):
    for z, mode in saved:
        z.SetIslandRemovalMode(mode)


def net_items(board, net):
    """Same-net copper items: (id, kind, layers, polysets per layer)."""
    items = []
    for t in board.Tracks():
        if t.GetNetname() != net:
            continue
        if t.GetClass() == "PCB_VIA":
            on = tuple(LAYERS)
            kind = "via"
        else:
            on = (t.GetLayer(),)
            kind = "track"
        polys = {}
        for L in on:
            ps = pcbnew.SHAPE_POLY_SET()
            t.TransformShapeToPolygon(ps, L, 0, ERR, pcbnew.ERROR_INSIDE)
            polys[L] = ps
        items.append((str(t.m_Uuid.AsString()), kind, on, polys))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetname() != net:
                continue
            polys = {}
            for L in LAYERS:
                if pad.IsOnLayer(L) and pad.FlashLayer(L):
                    ps = pcbnew.SHAPE_POLY_SET()
                    pad.TransformShapeToPolygon(ps, L, 0, ERR, pcbnew.ERROR_INSIDE)
                    polys[L] = ps
            if polys:
                items.append((str(pad.m_Uuid.AsString()), "pad", tuple(polys), polys))
    return items


def other_copper(board, net, layer):
    """Other-net copper on one layer: list of
    (label, net, polyset, rings, bbox_mm, movable). movable = an unlocked track or
    via, which a re-route can move; pads, graphics and zones stay put."""
    out = []

    def add(label, n, ps, movable=False):
        if ps.OutlineCount() == 0:
            return
        bb = ps.BBox()
        box = (bb.GetX() / MM, bb.GetY() / MM, (bb.GetX() + bb.GetWidth()) / MM, (bb.GetY() + bb.GetHeight()) / MM)
        out.append((label, n, ps, _rings(ps), box, movable))

    for t in board.Tracks():
        if t.GetNetname() == net or not t.IsOnLayer(layer):
            continue
        ps = pcbnew.SHAPE_POLY_SET()
        t.TransformShapeToPolygon(ps, layer, 0, ERR, pcbnew.ERROR_INSIDE)
        kind = "via" if t.GetClass() == "PCB_VIA" else "track"
        n = t.GetNetname() or "(no net)"
        add(f"{n} {kind}", n, ps, movable=not t.IsLocked() and bool(t.GetNetname()))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetname() == net or not (pad.IsOnLayer(layer) and pad.FlashLayer(layer)):
                continue
            ps = pcbnew.SHAPE_POLY_SET()
            pad.TransformShapeToPolygon(ps, layer, 0, ERR, pcbnew.ERROR_INSIDE)
            n = pad.GetNetname() or "(no net)"
            add(f"{fp.GetReference()}:{pad.GetNumber()} ({n})", n, ps)
            # NPTH / plated holes also block the pour on every layer
        for g in fp.GraphicalItems():
            if g.GetLayer() == layer:
                ps = pcbnew.SHAPE_POLY_SET()
                g.TransformShapeToPolygon(ps, layer, 0, ERR, pcbnew.ERROR_INSIDE)
                add(f"{fp.GetReference()} copper graphic", "", ps)
    for d in board.GetDrawings():
        if d.GetLayer() == layer:
            ps = pcbnew.SHAPE_POLY_SET()
            d.TransformShapeToPolygon(ps, layer, 0, ERR, pcbnew.ERROR_INSIDE)
            add("board copper graphic", "", ps)
    for z in board.Zones():
        if z.GetIsRuleArea() or z.GetNetname() == net or not z.IsOnLayer(layer):
            continue
        add(f"{z.GetNetname()} zone", z.GetNetname(), _copy(z.GetFilledPolysList(layer)))
    return out


def analyse(board, net_re, min_area=2.0, via_size=0.6):
    """Fill (in memory) and analyse every ground net. Returns a dict report."""
    refill(board, net_re, keep_islands=True)
    outline = pcbnew.SHAPE_POLY_SET()
    board.GetBoardPolygonOutlines(outline, False)
    keepouts = {L: pcbnew.SHAPE_POLY_SET() for L in LAYERS}
    for z in board.Zones():
        if z.GetIsRuleArea() and z.GetDoNotAllowZoneFills():
            for L in LAYERS:
                if z.IsOnLayer(L):
                    keepouts[L].BooleanAdd(z.Outline())

    report = {"nets": []}
    for net in sorted({z.GetNetname() for z in ground_zones(board, net_re)}):
        zones = [z for z in ground_zones(board, net_re) if z.GetNetname() == net]
        clr = max(z.GetLocalClearance() or 0 for z in zones) / MM
        minw = max(z.GetMinThickness() for z in zones) / MM
        ds = board.GetDesignSettings()
        clr = max(clr, ds.m_MinClearance / MM)
        need = 2 * clr + minw

        # fragments
        frags = []  # dict(layer, poly, area)
        zone_area = {}
        for L in LAYERS:
            za = pcbnew.SHAPE_POLY_SET()
            for z in zones:
                if z.IsOnLayer(L):
                    za.BooleanAdd(z.Outline())
            za.BooleanIntersection(outline)
            zone_area[L] = za
            for z in zones:
                if not z.IsOnLayer(L):
                    continue
                for sub in _components(z.GetFilledPolysList(L)):
                    a = _area(sub)
                    if a > 1e-4:
                        frags.append(dict(layer=L, poly=sub, area=a, anchors=set()))

        # anchors: same-net items touching each fragment
        items = net_items(board, net)
        for iid, kind, on, polys in items:
            for k, f in enumerate(frags):
                if f["layer"] in polys and _overlaps(polys[f["layer"]], _inflated(f["poly"], 0.01)):
                    f["anchors"].add((iid, kind))

        # clusters across layers: fragments sharing any anchor item are joined
        parent = list(range(len(frags)))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        by_item = {}
        for k, f in enumerate(frags):
            for a in f["anchors"]:
                by_item.setdefault(a[0], []).append(k)
        for ks in by_item.values():
            for k in ks[1:]:
                parent[find(k)] = find(ks[0])
        # same-layer groups: joined only by items on that layer (pads, tracks; not vias)
        lparent = list(range(len(frags)))

        def lfind(a):
            while lparent[a] != a:
                lparent[a] = lparent[lparent[a]]
                a = lparent[a]
            return a

        by_item_l = {}
        for k, f in enumerate(frags):
            for a in f["anchors"]:
                if a[1] != "via":
                    by_item_l.setdefault((a[0], f["layer"]), []).append(k)
        for ks in by_item_l.values():
            for k in ks[1:]:
                lparent[lfind(k)] = lfind(ks[0])

        clusters = {}
        for k in range(len(frags)):
            clusters.setdefault(find(k), []).append(k)
        anchored = [c for c in clusters.values() if any(frags[k]["anchors"] for k in c)]
        main = max(anchored, key=lambda c: sum(frags[k]["area"] for k in c)) if anchored else []
        main_set = set(main)
        for k, f in enumerate(frags):
            if k in main_set:
                f["kind"] = "main"
            elif f["anchors"]:
                f["kind"] = "cut-off"
            else:
                f["kind"] = "island"

        cop_by_layer = {L: other_copper(board, net, L) for L in LAYERS}

        # what fences each lost piece in: movable (re-routable) nets right at its edge
        for f in frags:
            f["fence"] = []
            if f["kind"] == "main" or f["area"] < min_area:
                continue
            g = _inflated(f["poly"], clr + 0.05)
            f["fence"] = sorted({c[1] for c in cop_by_layer[f["layer"]] if c[5] and _overlaps(g, c[2])})

        # can a via join a lost piece to the main ground on the other layer?
        vr = via_size / 2
        main_by_layer = {L: [frags[k]["poly"] for k in main if frags[k]["layer"] == L] for L in LAYERS}
        for f in frags:
            if f["kind"] == "main":
                continue
            other = [L for L in LAYERS if L != f["layer"]][0]
            a = _copy(f["poly"])
            a.Deflate(int((vr + 0.05) * MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, ERR)
            f["via_fits"] = False
            if a.OutlineCount() == 0:
                continue
            for m in main_by_layer[other]:
                b = _copy(m)
                b.Deflate(int((vr + 0.05) * MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, ERR)
                if b.OutlineCount() and _overlaps(a, b):
                    f["via_fits"] = True
                    break

        # dams between fragments on the same layer
        dams = []
        reach = need + 0.1  # each side: how far a dam's gap region may extend from a fragment
        for L in LAYERS:
            ks = [k for k, f in enumerate(frags) if f["layer"] == L and f["area"] >= 0.05]
            if len(ks) < 2:
                continue
            cop = cop_by_layer[L]
            copper = pcbnew.SHAPE_POLY_SET()
            for c in cop:
                copper.BooleanAdd(c[2])
            copper.BooleanAdd(keepouts[L])
            fill_all = pcbnew.SHAPE_POLY_SET()
            for k in ks:
                fill_all.BooleanAdd(frags[k]["poly"])
            free = _copy(zone_area[L])
            free.BooleanSubtract(copper)
            free.BooleanSubtract(fill_all)
            infl = {k: _inflated(frags[k]["poly"], reach) for k in ks}
            for ai, i in enumerate(ks):
                for j in ks[ai + 1:]:
                    if lfind(i) == lfind(j):
                        continue  # joined on this layer through a ground pad/track
                    if not infl[i].BBox().Intersects(infl[j].BBox()):
                        continue
                    x = _copy(infl[i])
                    x.BooleanIntersection(infl[j])
                    if x.OutlineCount() == 0:
                        continue
                    x.BooleanIntersection(free)
                    if x.OutlineCount() == 0:
                        continue
                    for comp in _components(x):
                        if _area(comp) < 0.002:
                            continue
                        g = _inflated(comp, 0.02)
                        if not (_overlaps(g, frags[i]["poly"]) and _overlaps(g, frags[j]["poly"])):
                            continue
                        px, py = _xy(comp)
                        near = []
                        for label, n, ps, rings, box, movable in cop:
                            if box[0] - 2 > px or box[2] + 2 < px or box[1] - 2 > py or box[3] + 2 < py:
                                continue
                            d = min(_ring_dist(px, py, r) for r in rings)
                            if ps.Contains(pcbnew.VECTOR2I(int(px * MM), int(py * MM))):
                                d = 0.0
                            near.append((d, label, n, rings, movable))
                        near.sort()
                        sides, gap = near[:1], None
                        for cand in near[1:]:
                            # the other side of the gap: nearest item not touching the first
                            # (two segments of one trace meet at a corner, gap 0)
                            g2 = _pair_gap(sides[0][3], cand[3], px, py) if sides else None
                            if g2 is not None and g2 > 0.01:
                                sides.append(cand)
                                gap = g2
                                break
                        fi, fj = frags[i], frags[j]
                        kinds = sorted((fi["kind"] == "main", fj["kind"] == "main"))
                        if kinds == [False, False]:
                            continue  # between two lost pieces: shows up once one is joined
                        lost = [f for f in (fi, fj) if f["kind"] != "main"]
                        behind = lost[0]["area"] if lost else min(fi["area"], fj["area"])
                        if behind < min_area:
                            continue
                        if gap is not None and gap >= need - 0.01:
                            continue  # wide enough; the pieces part elsewhere
                        # where the gap's two sides are, so a keepout can hold it open
                        sx = [(_nearest_on(s[3], px, py), s[4]) for s in sides]
                        dams.append(dict(layer=LAYERS[L], x=round(px, 3), y=round(py, 3),
                                         gap=round(gap, 3) if gap is not None else None,
                                         need=round(need, 3),
                                         items=[s[1] for s in sides],
                                         nets=sorted({s[2] for s in sides if s[2]}),
                                         movable_nets=sorted({s[2] for s in sides if s[4] and s[2]}),
                                         sides=[dict(x=round(p[0], 3), y=round(p[1], 3), movable=m) for p, m in sx],
                                         fixable=any(s[4] for s in sides),
                                         behind=round(behind, 2),
                                         blocking=bool(lost)))
        # de-duplicate dams that sit on top of each other (same pair seen twice)
        uniq = []
        for d in sorted(dams, key=lambda d: (-d["blocking"], -d["behind"])):
            if any(u["layer"] == d["layer"] and math.hypot(u["x"] - d["x"], u["y"] - d["y"]) < 0.3 for u in uniq):
                continue
            uniq.append(d)

        layers_out = []
        for L, name in LAYERS.items():
            za = _area(zone_area[L])
            if za <= 0:
                continue
            # area that could hold pour at all: zone minus other-net copper grown by
            # the zone clearance (and minus fill keepouts)
            avail = _copy(zone_area[L])
            blocked = pcbnew.SHAPE_POLY_SET()
            for c in cop_by_layer[L]:
                blocked.BooleanAdd(c[2])
            blocked.Inflate(int(clr * MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, ERR)
            blocked.BooleanAdd(keepouts[L])
            avail.BooleanSubtract(blocked)
            av = _area(avail)
            main_a = sum(f["area"] for f in frags if f["layer"] == L and f["kind"] == "main")
            isl = sum(f["area"] for f in frags if f["layer"] == L and f["kind"] == "island")
            cut = sum(f["area"] for f in frags if f["layer"] == L and f["kind"] == "cut-off")
            layers_out.append(dict(layer=name, zone_area=round(za, 1), available=round(av, 1),
                                   main=round(main_a, 1), coverage=round(100 * main_a / za, 1),
                                   reach=round(100 * main_a / av, 1) if av else 0.0,
                                   islands=round(isl, 2), cut_off=round(cut, 2)))
        lost = [dict(layer=LAYERS[f["layer"]], kind=f["kind"], area=round(f["area"], 2),
                     x=round(_xy(f["poly"])[0], 2), y=round(_xy(f["poly"])[1], 2),
                     via_fits=f["via_fits"], fence=f["fence"])
                for f in frags if f["kind"] != "main" and f["area"] >= min_area]
        lost.sort(key=lambda d: -d["area"])
        report["nets"].append(dict(net=net, zone_clearance=round(clr, 3), min_width=round(minw, 3),
                                   gap_needed=round(need, 3), layers=layers_out, lost=lost, dams=uniq,
                                   fragments=len(frags)))
        report.setdefault("_draw", []).append(dict(frags=frags, zone_area=zone_area, dams=uniq, net=net,
                                                   copper=cop_by_layer))
    report["min_area"] = min_area
    report["lost_count"] = sum(len(n["lost"]) for n in report["nets"])
    report["blocking_dams"] = sum(1 for n in report["nets"] for d in n["dams"] if d["blocking"])
    report["dams"] = sum(len(n["dams"]) for n in report["nets"])
    report["fixable_dams"] = sum(1 for n in report["nets"] for d in n["dams"] if d["fixable"])
    report["fixable_dam_area"] = round(sum(d["behind"] for n in report["nets"] for d in n["dams"] if d["fixable"]), 1)
    report["coverage"] = {f"{n['net']} {l['layer']}": l["coverage"] for n in report["nets"] for l in n["layers"]}
    report["reach"] = {f"{n['net']} {l['layer']}": l["reach"] for n in report["nets"] for l in n["layers"]}
    report["unreached_mm2"] = round(sum(l["available"] - l["main"] for n in report["nets"] for l in n["layers"]), 1)
    return report


def print_report(report, name, quiet=False):
    for n in report["nets"]:
        cov = ", ".join(f"{l['layer']} {l['reach']:.1f}%" for l in n["layers"])
        print(f"{name}: {n['net']} pour reach {cov}; {len(n['lost'])} lost pieces >= {report['min_area']:g} mm2; "
              f"{sum(d['blocking'] for d in n['dams'])} blocking dams, "
              f"{sum(not d['blocking'] for d in n['dams'])} via-joined dams, "
              f"{sum(d['fixable'] for d in n['dams'])} of them fixable by re-routing "
              f"(pour needs a {n['gap_needed']:.2f} mm gap)")
        if quiet:
            continue
        for l in n["layers"]:
            print(f"  {l['layer']}: zone {l['zone_area']:.0f} mm2, could hold pour {l['available']:.0f} mm2, "
                  f"main ground {l['main']:.0f} mm2 (reach {l['reach']:.1f}%, coverage of zone "
                  f"{l['coverage']:.1f}%), islands {l['islands']:.1f} mm2, cut off {l['cut_off']:.1f} mm2")
        for f in n["lost"]:
            fit = "a via fits (run gnd_via_place.py --stitch)" if f["via_fits"] else "no room for a via"
            if f.get("fence"):
                fit += f"; fenced by {', '.join(f['fence'])}"
            print(f"  LOST  {f['layer']} {f['kind']:<7} {f['area']:7.2f} mm2 at ({f['x']:.2f}, {f['y']:.2f}) - {fit}")
        for d in n["dams"]:
            tag = "DAM  " if d["blocking"] else "dam  "
            gap = f"{d['gap']:.2f}" if d["gap"] is not None else "?"
            print(f"  {tag}{d['layer']} at ({d['x']:.2f}, {d['y']:.2f}) gap {gap}/{d['need']:.2f} mm "
                  f"between {' and '.join(d['items'])}; {d['behind']:.1f} mm2 behind it"
                  + ("" if d["blocking"] else " (joined through the other layer)")
                  + ("" if d["fixable"] else " [fixed copper: placement only]"))


def write_svg(report, path):
    """One panel per layer: other-net copper grey, main ground green, islands red,
    cut-off pieces orange, blocking dams blue rings, via-joined dams light-blue rings."""
    d = report["_draw"][0]
    allbb = None
    for L, za in d["zone_area"].items():
        if za.OutlineCount():
            bb = za.BBox()
            box = (bb.GetX() / MM, bb.GetY() / MM, (bb.GetX() + bb.GetWidth()) / MM, (bb.GetY() + bb.GetHeight()) / MM)
            allbb = box if allbb is None else (min(allbb[0], box[0]), min(allbb[1], box[1]),
                                               max(allbb[2], box[2]), max(allbb[3], box[3]))
    if allbb is None:
        return
    x0, y0, x1, y1 = allbb
    w, h = x1 - x0, y1 - y0
    pad = 2.0
    panels = [L for L in LAYERS if d["zone_area"][L].OutlineCount()]
    W = (w + 2 * pad) * len(panels)
    H = h + 2 * pad + 4

    def path_of(ps, ox):
        parts = []
        for i in range(ps.OutlineCount()):
            chains = [ps.Outline(i)] + [ps.Hole(i, k) for k in range(ps.HoleCount(i))]
            for ch in chains:
                pts = [(ch.CPoint(k).x / MM - x0 + pad + ox, ch.CPoint(k).y / MM - y0 + pad + 4)
                       for k in range(ch.PointCount())]
                if pts:
                    parts.append("M" + " L".join(f"{x:.3f},{y:.3f}" for x, y in pts) + " Z")
        return " ".join(parts)

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W:.2f} {H:.2f}" '
           f'width="{W * 8:.0f}" height="{H * 8:.0f}" style="background:#111">']
    colours = {"main": "#3a9d5d", "island": "#e5484d", "cut-off": "#f5a524"}
    for p, L in enumerate(panels):
        ox = p * (w + 2 * pad)
        out.append(f'<text x="{ox + pad:.2f}" y="3" font-size="2.2" fill="#ddd" font-family="sans-serif">'
                   f'{LAYERS[L]} {d["net"]}: green main, red island (deleted by KiCad), orange cut off, '
                   f'blue ring = dam</text>')
        out.append(f'<path d="{path_of(d["zone_area"][L], ox)}" fill="#222" stroke="#555" stroke-width="0.1" '
                   f'fill-rule="evenodd"/>')
        for c in d["copper"][L]:
            out.append(f'<path d="{path_of(c[2], ox)}" fill="#8a8f98" fill-rule="evenodd"/>')
        for f in d["frags"]:
            if f["layer"] == L:
                out.append(f'<path d="{path_of(f["poly"], ox)}" fill="{colours[f["kind"]]}" '
                           f'fill-opacity="0.85" fill-rule="evenodd"/>')
        for dm in d["dams"]:
            if dm["layer"] == LAYERS[L]:
                col = "#3b82f6" if dm["blocking"] else "#7dd3fc"
                out.append(f'<circle cx="{dm["x"] - x0 + pad + ox:.3f}" cy="{dm["y"] - y0 + pad + 4:.3f}" r="1.2" '
                           f'fill="none" stroke="{col}" stroke-width="0.35"/>')
    out.append("</svg>")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(out))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("board")
    ap.add_argument("--net-pattern", default="GND")
    ap.add_argument("--min-area", type=float, default=2.0, help="report lost pieces/dams from this size, mm2")
    ap.add_argument("--json", help="also write the report here")
    ap.add_argument("--svg", help="also draw a map of the pour (first ground net) here")
    ap.add_argument("--quiet", action="store_true", help="one summary line per net")
    args = ap.parse_args()
    try:
        board = pcbnew.LoadBoard(args.board)
    except Exception as e:  # noqa: BLE001
        print(f"{args.board}: failed to load ({e})", file=sys.stderr)
        return 2
    rep = analyse(board, re.compile(args.net_pattern, re.I), args.min_area)
    print_report(rep, os.path.basename(args.board), args.quiet)
    if args.svg and rep.get("_draw"):
        write_svg(rep, args.svg)
    rep.pop("_draw", None)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(rep, fh, indent=1)
    return 1 if rep["lost_count"] else 0


if __name__ == "__main__":
    sys.exit(main())
