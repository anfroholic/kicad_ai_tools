#!/usr/bin/env python3
"""Compare a board's routing with the user's hand-routed style.

Run with KiCad's bundled Python (it needs the pcbnew module):

    python style_check.py BOARD.kicad_pcb [BOARD2.kicad_pcb ...] [--json OUT.json]

The targets come from the 45 two-layer boards in this repo that the user routed
by hand (last committed before 2026-10-26, measured 2026-11-14). Each target is
the value 90% of those boards meet (10th or 90th percentile). The Freerouting-
routed _s3 boards of that date missed most of them; see "Routing style" in CLAUDE.md.

  F.Cu share   share of signal + power track length on F.Cu      >= 0.79
  bundled      share of side-by-side track length (parallel, other
               net, same layer, >= 1 mm overlap) at the 0.15 mm
               clearance gap, i.e. packed into bundles            >= 0.44
  45deg bends  share of bends that turn 45 degrees                >= 0.93
  B.Cu run     median B.Cu length per signal net that uses B.Cu   <= 12 mm
  vias/net     signal vias per signal net                         <= 1.0
  widths       most-used signal width 0.2 mm, power 0.5 mm         (info)

Ground nets (name contains GND) are left out of everything except via counts.
Exit code: 0 = every target met, 1 = some missed.
"""
import argparse
import json
import math
import re
import sys

import pcbnew

TARGETS = [  # key, label, op, value
    ("fcu_share", "F.Cu share", ">=", 0.79),
    ("bundled", "bundled", ">=", 0.44),
    ("bend45", "45deg bends", ">=", 0.93),
    ("bcu_run_mm", "B.Cu run (mm)", "<=", 12.0),
    ("vias_per_net", "vias/net", "<=", 1.0),
]
POWER = re.compile(r"(^|[^A-Z])(\+?\d+V\d*|V\d+V\d*|3V3|5V|12V|24V|VBUS\w*|VCC|VDD|VIN|VBAT|VMOT|VM|PWR|VSYS|VOUT"
                   r"|VREG\w*)([^A-Z]|$)")


def cat(net):
    n = net.upper().lstrip("/")
    if "GND" in n:
        return "gnd"
    return "power" if n.startswith("+") or POWER.search(n) else "signal"


def measure(path):
    b = pcbnew.LoadBoard(path)
    nm = 1e6
    segs, vias = [], []
    for t in b.GetTracks():
        net = t.GetNetname()
        if t.GetClass() == "PCB_VIA":
            vias.append(cat(net))
            continue
        s, e = t.GetStart(), t.GetEnd()
        segs.append(dict(x1=s.x / nm, y1=s.y / nm, x2=e.x / nm, y2=e.y / nm, w=round(t.GetWidth() / nm, 3),
                         layer=t.GetLayer(), net=net, cat=cat(net), arc=t.GetClass() == "PCB_ARC",
                         L=t.GetLength() / nm))
    r = {"board": path}
    live = [s for s in segs if s["cat"] != "gnd"]
    tot = sum(s["L"] for s in live) or 1
    r["fcu_share"] = round(sum(s["L"] for s in live if s["layer"] == pcbnew.F_Cu) / tot, 3)

    # widths: most-used (by length) per category
    for c in ("signal", "power"):
        d = {}
        for s in segs:
            if s["cat"] == c:
                d[s["w"]] = d.get(s["w"], 0) + s["L"]
        r[f"{c}_width"] = max(d, key=d.get) if d else None

    # bends between exactly two straight pieces of one net on one layer
    ends = {}
    for i, s in enumerate(segs):
        if not s["arc"]:
            for p in ((s["x1"], s["y1"]), (s["x2"], s["y2"])):
                ends.setdefault((round(p[0], 3), round(p[1], 3), s["layer"]), []).append(i)
    n45 = nbend = 0
    for (x, y, _), ids in ends.items():
        if len(ids) != 2:
            continue
        vec = []
        for s in (segs[ids[0]], segs[ids[1]]):
            far = (s["x2"], s["y2"]) if math.hypot(s["x1"] - x, s["y1"] - y) < 1e-3 else (s["x1"], s["y1"])
            vec.append((far[0] - x, far[1] - y))
        (ax, ay), (cx, cy) = vec
        na, nc = math.hypot(ax, ay), math.hypot(cx, cy)
        if na < 1e-3 or nc < 1e-3:
            continue
        turn = 180 - math.degrees(math.acos(max(-1, min(1, (ax * cx + ay * cy) / na / nc))))
        if turn >= 1:
            nbend += 1
            n45 += abs(turn - 45) < 2
    r["bend45"] = round(n45 / nbend, 3) if nbend else None

    # side-by-side gaps: for each non-ground piece >= 1 mm, its nearest parallel
    # neighbour of another non-ground net on the same layer (within 1 mm gap)
    S = [s for s in live if not s["arc"] and s["L"] >= 1.0]
    for s in S:
        dx, dy = s["x2"] - s["x1"], s["y2"] - s["y1"]
        n = math.hypot(dx, dy)
        s["u"] = (dx / n, dy / n)
        s["box"] = (min(s["x1"], s["x2"]) - 2, max(s["x1"], s["x2"]) + 2,
                    min(s["y1"], s["y2"]) - 2, max(s["y1"], s["y2"]) + 2)
    at_clear = near = 0.0
    for a in S:
        best = None
        for c in S:
            if c is a or c["net"] == a["net"] or c["layer"] != a["layer"]:
                continue
            if c["box"][0] > a["box"][1] or c["box"][1] < a["box"][0] or \
                    c["box"][2] > a["box"][3] or c["box"][3] < a["box"][2]:
                continue
            if abs(a["u"][0] * c["u"][1] - a["u"][1] * c["u"][0]) > 0.02:
                continue
            px, py = c["x1"] - a["x1"], c["y1"] - a["y1"]
            d = abs(px * a["u"][1] - py * a["u"][0])
            if d > 2.0:
                continue
            t1 = px * a["u"][0] + py * a["u"][1]
            t2 = (c["x2"] - a["x1"]) * a["u"][0] + (c["y2"] - a["y1"]) * a["u"][1]
            ov = min(max(t1, t2), a["L"]) - max(min(t1, t2), 0)
            if ov < 1.0:
                continue
            g = d - (a["w"] + c["w"]) / 2
            if best is None or g < best[0]:
                best = (g, ov)
        if best and best[0] < 1.0:
            near += best[1]
            if best[0] < 0.175:      # the 0.15 mm clearance gap (0.05 mm bins)
                at_clear += best[1]
    r["bundled"] = round(at_clear / near, 3) if near else None

    sig_nets = {s["net"] for s in segs if s["cat"] == "signal"}
    r["vias_per_net"] = round(sum(v == "signal" for v in vias) / max(1, len(sig_nets)), 2)
    bl = {}
    for s in segs:
        if s["cat"] == "signal" and s["layer"] == pcbnew.B_Cu:
            bl[s["net"]] = bl.get(s["net"], 0) + s["L"]
    runs = sorted(bl.values())
    r["bcu_run_mm"] = round(runs[len(runs) // 2], 1) if runs else 0.0
    r["bcu_nets"] = f"{len(runs)}/{len(sig_nets)}"
    return r


def report(r):
    ok = True
    print(r["board"])
    for key, label, op, val in TARGETS:
        v = r[key]
        good = v is None or (v >= val if op == ">=" else v <= val)
        ok &= good
        print(f"  {label:<14} {'-' if v is None else v:>7}   target {op} {val:<5}  {'ok' if good else 'MISS'}")
    print(f"  {'widths':<14} signal {r['signal_width']} mm, power {r['power_width']} mm   (hand style: 0.2 / 0.5)")
    print(f"  {'B.Cu nets':<14} {r['bcu_nets']} signal nets use B.Cu")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("boards", nargs="+")
    ap.add_argument("--json", help="write the measurements here")
    args = ap.parse_args()
    res = [measure(p) for p in args.boards]
    ok = all([report(r) for r in res])
    if args.json:
        json.dump(res, open(args.json, "w", encoding="utf-8"), indent=1)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
