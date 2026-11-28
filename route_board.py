#!/usr/bin/env python3
"""Route one board end to end, following the CLAUDE.md routing policy.

Run with KiCad's bundled Python (it needs pcbnew):

    python tools/route_board.py BOARD.kicad_pcb [--from-scratch] [--passes 20]
        [--style hand|top|pour] [--tries 4] [--fr-timeout 30] [--repair-rounds 3] [--libs DIR] [--freerouting PATH]
        [--zone-clearance 0.2] [--zone-min-width 0.15] [--keep-zones]

Works IN PLACE on BOARD (copy the cad_files folder somewhere first if you want
to compare). Close the board in KiCad first. Steps:

 0. Preflight: kicad-cli, the pcbnew Specctra API, and Freerouting
    (tools/freerouting*.jar with Java 21+, %LOCALAPPDATA%/freerouting/freerouting.exe,
    or the KiCad Freerouting plugin's jar).
 1. --from-scratch: delete every unlocked track and via, except ground vias,
    which are kept and locked (stitching vias survive a re-route).
 2. Ground pour settings: every ground zone gets --zone-clearance and
    --zone-min-width (the pour then passes any gap of 2 x clearance + min width).
    --keep-zones leaves them as they are.
 3. tools/gnd_via_place.py: locked via beside every SMD ground pad.
 4. Route --tries variants of the --style set in parallel, each in a scratch
    copy, and keep the best (see VARIANTS; hand = the user's hand-routed style). Each variant: export Specctra DSN (padless footprints
    such as logos are dropped in memory only), tune the DSN, run Freerouting
    headless (neck-down floor = minimum track width / 0.75, since Freerouting trims
    some necked pieces to 3/4 width), import
    the SES, refill zones, then tools/gnd_via_place.py --stitch until no ground
    piece is cut off or islanded (at most 3 rounds); dangling via/track stubs
    the router leaves are deleted. Scored on: unrouted, DRC violations, lost
    ground pieces, ground area the pour does not reach, and pour dams that a
    re-route could open. Freerouting is not deterministic, so if no variant is
    fully routed and DRC clean another batch runs (--batches).
 5. Pour repair (--repair-rounds): for each lost ground piece that is fenced
    in by movable tracks, and each dam that tools/pour_check.py says a re-route
    could open, rip up only those nets and re-route just them (everything else is
    locked for the run): fence nets with the pour spacing rule, dam nets with a
    temporary keepout in the DSN holding the gap open. Then stitch and measure.
    Kept only if the board is still fully routed, DRC is no worse, and the
    score is better.
 6. Final DRC with schematic parity, ERC, tools/gnd_via_check.py and
    tools/pour_check.py.
 7. What's Here: rebuild this board's catalog page (renders, layer views,
    stats) and whats_here/site/index.html, so the catalog shows the new
    routing. Skipped for a board outside the repo (a scratch copy) or with
    --no-catalog. A catalog failure is reported but does not change the exit code.

--libs DIR points KiCad at stock libraries for this run (DIR/footprints,
DIR/symbols, DIR/3dmodels), for machines without KiCad's libraries installed;
without them, DRC/ERC report every stock part as "library not found".

Exit code: 0 = DRC, parity, ERC, the ground-via check and the pour check all
clean; 1 = something to fix (see the summary); 2 = preflight failed.
"""
import argparse
import concurrent.futures
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

import pcbnew

TOOLS = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable
BIN = os.path.dirname(PY)
CLI = os.path.join(BIN, "kicad-cli.exe" if os.name == "nt" else "kicad-cli")

# Routing variants tried in parallel (--tries N uses the first N; --variants picks by name).
#   spacing: DSN track/via spacing = the gap the pour needs, routed in two stages
#            (spaced first; the leftovers at normal clearance with stage 1 locked)
#   via_cost: Freerouting via cost (its default is 50); higher = fewer vias,
#            and every signal via punches a hole in both pours
#   fanout: False turns off Freerouting's escape pre-pass, which otherwise pulls a
#            2.5-4.5 mm stub and a via off most SMD pins before routing starts
#   layer_costs: {layer: cost}, the trace cost on that layer in every direction,
#            passed in a Freerouting rules file (-dr). Any layer given here loses
#            the horizontal/vertical preference Freerouting otherwise picks itself
#            (1.7-2.5x cost against it, which fills the board with full-length
#            tracks that cut the pour into strips). A higher cost keeps that layer
#            clear, so it stays a near-solid ground plane that every island on the
#            other layer can be stitched to.
#   widths: True = route at the hand-routed widths (HAND_WIDTHS) instead of the
#            net-class widths; see tune_dsn
#   fr: other Freerouting settings, {"router.x.y": value}
#   style: which --style the variant belongs to
#
# --style hand (the default) copies the user's hand-routed boards (measured
# 2026-11-14 over 45 two-layer boards; see "Routing style" in CLAUDE.md): signals
# on F.Cu at 0.2 mm, packed at plain clearance so they run as bundles, power at
# 0.5 mm, B.Cu only for short crossings, few vias. No pour spacing: the pour flows
# around a bundle, not between its tracks.
# --style pour is the older set that spaces every track for the pour.
VARIANTS = [
    {"name": "hand-B4", "style": "hand", "widths": True, "fanout": False, "via_cost": 100,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 4.0}},
    {"name": "hand-B2", "style": "hand", "widths": True, "fanout": False, "via_cost": 100,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 2.0}},
    {"name": "hand-B4+fewer-vias", "style": "hand", "widths": True, "fanout": False, "via_cost": 250,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 4.0}},
    {"name": "hand-B3", "style": "hand", "widths": True, "fanout": False, "via_cost": 150,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 3.0}},
    # --style top: F.Cu carries everything it can; B.Cu is priced far above F.Cu so
    # it is used only to cross, and on B.Cu every signal/power track and via keeps
    # the pour gap (layer_clearance "pour") so the ground plane flows around each hop.
    # Measured on 16x2_lcd_s3 2026-11-15 (60 passes): B15 fully routed and DRC clean;
    # B20/B30 left 1-2 connections; B10+cheap-vias once ran past the 30 min timeout.
    {"name": "top-B15", "style": "top", "widths": True, "fanout": False, "via_cost": 50,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 15.0}, "layer_clearance": {"B.Cu": "pour"}},
    {"name": "top-B10", "style": "top", "widths": True, "fanout": False, "via_cost": 50,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 10.0}, "layer_clearance": {"B.Cu": "pour"}},
    {"name": "top-B20", "style": "top", "widths": True, "fanout": False, "via_cost": 50,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 20.0}, "layer_clearance": {"B.Cu": "pour"}},
    {"name": "top-B30", "style": "top", "widths": True, "fanout": False, "via_cost": 50,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 30.0}, "layer_clearance": {"B.Cu": "pour"}},
    {"name": "top-B10+cheap-vias", "style": "top", "widths": True, "fanout": False, "via_cost": 25,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 10.0}, "layer_clearance": {"B.Cu": "pour"}},
    {"name": "top-B10-tight", "style": "top", "widths": True, "fanout": False, "via_cost": 50,
     "layer_costs": {"F.Cu": 1.0, "B.Cu": 10.0}},
    {"name": "plain", "style": "pour"},
    {"name": "pour-spacing", "style": "pour", "spacing": True},
    {"name": "fewer-vias", "style": "pour", "via_cost": 100},
    {"name": "pour-spacing+fewer-vias", "style": "pour", "spacing": True, "via_cost": 100},
    {"name": "no-fanout", "style": "pour", "fanout": False},
    {"name": "no-fanout+free-dir", "style": "pour", "fanout": False, "layer_costs": {"F.Cu": 1.0, "B.Cu": 1.0}},
    {"name": "no-fanout+B2", "style": "pour", "fanout": False, "layer_costs": {"F.Cu": 1.0, "B.Cu": 2.0}},
]
# Track widths of the hand style (mm). Power = nets matched by POWER_NET.
HAND_WIDTHS = {"signal": 0.2, "power": 0.5}
POWER_NET = re.compile(r"(^|[^A-Z])(\+?\d+V\d*|V\d+V\d*|3V3|5V|12V|24V|VBUS\w*|VCC|VDD|VIN|VBAT|VMOT|VM|PWR|VSYS|VOUT"
                       r"|VREG\w*)([^A-Z]|$)")


def is_power_net(name):
    n = name.strip('"').upper().lstrip("/")
    return "GND" in n or n.startswith("+") or bool(POWER_NET.search(n))
# Measured 2026-11-10 on servo_s3 and stack_light_s3 (one run per variant, before
# pour repair): every variant reached about 89% (F.Cu) and 96% (B.Cu) of the pour
# area, with 0-3 lost pieces; the spread is run-to-run noise. Making B.Cu dearer
# (B2, also B3) pushed tracks onto F.Cu and cost F.Cu reach (87-88%) with no gain on
# B.Cu, which already stays near-solid. The stitch and repair steps, not these
# settings, are what keep the pour joined. --style pour runs the first four "pour"
# variants by default; --style hand (default) the four "hand" ones.
# Measured 2026-11-14 on 16x2_lcd_s3 (staged re-route, B.Cu cost 4, via cost 100,
# 0.2 mm signals): 89% of signal track on F.Cu, 0.70 signal vias per net, fully
# routed and DRC clean (the user's hand-routed 16x2_lcd: 95%, 0.60).


def log(msg):
    print(msg, flush=True)


def refresh_catalog(board):
    """Rebuild this board's What's Here page (whats_here/site), so the catalog shows the new routing.
    Never fails the routing run: problems are only logged."""
    repo = os.path.dirname(TOOLS)
    script = os.path.join(repo, "whats_here", "build_catalog.py")
    try:
        rel = os.path.relpath(board, repo).replace(os.sep, "/")
    except ValueError:  # another drive on Windows
        rel = "../"
    if rel.startswith("../") or not os.path.exists(script):
        log("What's Here     : skipped (board is not in the repo)")
        return
    r = run([PY, script, "--only", rel], timeout=900)
    out = (r.stdout + r.stderr).strip().splitlines()
    built = next((ln for ln in out if " boards found; building " in ln), "")
    if r.returncode == 0 and "building 0," in built and "0 unchanged" in built:
        log(f"What's Here     : skipped ({rel} is not a catalog board)")
    elif r.returncode == 0:
        log(f"What's Here     : updated whats_here/site for {rel}")
    else:
        log(f"What's Here     : FAILED (exit {r.returncode}); run whats_here/build_catalog.py --only {rel}")
        for line in out[-8:]:
            log("   " + line)


def run(cmd, env=None, check=False, timeout=None):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=timeout)
    except subprocess.TimeoutExpired:  # the child is killed; report it as a failed run
        return subprocess.CompletedProcess(cmd, -9, "", f"timed out after {timeout:.0f} s")
    if check and r.returncode not in (0,):
        sys.exit(f"failed ({r.returncode}): {' '.join(cmd)}\n{r.stdout}\n{r.stderr}")
    return r


# ------------------------------------------------------------------ preflight
def java_major(java):
    r = run([java, "-version"])
    m = re.search(r'version "(\d+)', r.stderr + r.stdout)
    return int(m.group(1)) if m else 0


def find_freerouting(explicit):
    """Return a command prefix that runs Freerouting, or None."""
    if explicit:
        if explicit.lower().endswith(".jar"):
            java = shutil.which("java")
            return [java, "-jar", explicit] if java and java_major(java) >= 21 else None
        return [explicit]
    java = shutil.which("java")
    jars = sorted(glob.glob(os.path.join(TOOLS, "freerouting*.jar")))
    docs = os.path.join(os.path.expanduser("~"), "Documents", "KiCad")
    jars += glob.glob(os.path.join(docs, "*", "3rdparty", "plugins",
                                   "app_freerouting_kicad-plugin", "jar", "*.jar"))

    def jar_version(path):
        # newest Freerouting wins: a plain sort put KiCad/9.0's 2.1.0 after 10.0's 2.5.0
        m = re.search(r"freerouting-(\d+(?:\.\d+)*)", os.path.basename(path), re.I)
        return tuple(int(x) for x in m.group(1).split(".")) if m else (0,)
    jars.sort(key=jar_version)
    exe = os.path.join(os.environ.get("LOCALAPPDATA", ""), "freerouting", "freerouting.exe")
    # The exe ships its own runtime; a jar needs Java 21+ on PATH.
    if os.path.exists(exe):
        return [exe]
    if jars and java and java_major(java) >= 21:
        return [java, "-jar", jars[-1]]
    return None


def preflight(board, fr_cmd):
    ok = True
    if not os.path.exists(CLI):
        log(f"PREFLIGHT: kicad-cli not found next to {PY}")
        ok = False
    else:
        log(f"kicad-cli {run([CLI, 'version']).stdout.strip()}")
    if not (hasattr(pcbnew, "ExportSpecctraDSN") and hasattr(pcbnew, "ImportSpecctraSES")):
        log("PREFLIGHT: this pcbnew has no Specctra API - stop and ask")
        ok = False
    else:
        log(f"pcbnew {pcbnew.Version()} with Specctra export/import")
    if not fr_cmd:
        log("PREFLIGHT: Freerouting 2.x not found (install it via the KiCad Plugin & Content "
            "Manager or put the release jar in tools/; a jar needs a Java 21+ JDK)")
        ok = False
    else:
        log(f"freerouting: {' '.join(fr_cmd)}")
    d, n = os.path.split(os.path.abspath(board))
    if os.path.exists(os.path.join(d, f"~{n}.lck")):
        log("PREFLIGHT: the board is open in KiCad (lock file present) - close it first")
        ok = False
    return ok


# ------------------------------------------------------------------ pcbnew steps
# Each runs in its own process (see step()).
def strip_routing(path, pattern):
    net_re = re.compile(pattern, re.I)
    b = pcbnew.LoadBoard(path)
    removed = kept = 0
    for t in list(b.Tracks()):
        if t.GetClass() == "PCB_VIA" and net_re.search(t.GetNetname() or ""):
            t.SetLocked(True)
            kept += 1
        elif not t.IsLocked():
            b.Remove(t)
            removed += 1
    b.Save(path)
    log(f"from scratch: removed {removed} tracks/vias, kept and locked {kept} ground vias")


def set_zones(path, pattern, clearance, min_width):
    """Ground zones: set clearance and minimum width (mm)."""
    net_re = re.compile(pattern, re.I)
    b = pcbnew.LoadBoard(path)
    changed = []
    for z in b.Zones():
        if z.GetIsRuleArea() or not net_re.search(z.GetNetname() or ""):
            continue
        old = (z.GetLocalClearance() or 0, z.GetMinThickness())
        z.SetLocalClearance(int(round(float(clearance) * 1e6)))
        z.SetMinThickness(int(round(float(min_width) * 1e6)))
        if old != (z.GetLocalClearance(), z.GetMinThickness()):
            changed.append(f"{z.GetNetname()} {old[0] / 1e6:g}/{old[1] / 1e6:g}")
    b.Save(path)
    if changed:
        log(f"ground zones set to clearance {float(clearance):g} / min width {float(min_width):g} mm "
            f"(were {', '.join(changed)})")


def board_info(path, pattern):
    """Print JSON: minimum track width (um) and the gap the ground pour needs (mm)."""
    net_re = re.compile(pattern, re.I)
    b = pcbnew.LoadBoard(path)
    ds = b.GetDesignSettings()
    need = 0.0
    for z in b.Zones():
        if z.GetIsRuleArea() or not net_re.search(z.GetNetname() or ""):
            continue
        clr = max((z.GetLocalClearance() or 0), ds.m_MinClearance) / 1e6
        need = max(need, 2 * clr + z.GetMinThickness() / 1e6)
    print("INFO " + json.dumps({"min_track_um": ds.m_TrackMinWidth / 1e3, "pour_gap": round(need, 3),
                                "edge_clear": round(ds.m_CopperEdgeClearance / 1e6, 3)}))


def export_dsn(path, dsn):
    b = pcbnew.LoadBoard(path)
    for fp in list(b.GetFootprints()):
        if fp.GetPadCount() == 0:
            b.Remove(fp)
    if not pcbnew.ExportSpecctraDSN(b, dsn):
        sys.exit("Specctra DSN export failed")


def lock_routing(path, listfile):
    """Lock every unlocked track/via; remember which, so unlock_routing can undo it.
    Locked items export as (type fix): Freerouting keeps them and its optimizer
    won't pull them back to the tight clearance."""
    b = pcbnew.LoadBoard(path)
    ids = []
    for t in b.Tracks():
        if not t.IsLocked():
            t.SetLocked(True)
            ids.append(t.m_Uuid.AsString())
    b.Save(path)
    with open(listfile, "w", encoding="utf-8") as fh:
        fh.write("\n".join(ids))


def unlock_routing(path, listfile):
    ids = set(open(listfile, encoding="utf-8").read().split())
    b = pcbnew.LoadBoard(path)
    for t in b.Tracks():
        if t.m_Uuid.AsString() in ids:
            t.SetLocked(False)
    b.Save(path)


def strip_nets(path, netfile):
    """Remove the unlocked tracks/vias of the nets listed in netfile (one per line),
    so Freerouting re-routes only those."""
    want = set(l for l in open(netfile, encoding="utf-8").read().splitlines() if l)
    b = pcbnew.LoadBoard(path)
    for t in list(b.Tracks()):
        if t.GetNetname() in want and not t.IsLocked():
            b.Remove(t)
    b.Save(path)


def remove_items(path, idfile):
    """Delete the unlocked tracks/vias whose UUIDs are listed (dangling router debris)."""
    ids = set(open(idfile, encoding="utf-8").read().split())
    b = pcbnew.LoadBoard(path)
    n = 0
    for t in list(b.Tracks()):
        if t.m_Uuid.AsString() in ids and not t.IsLocked():
            b.Remove(t)
            n += 1
    b.Save(path)
    log(f"removed {n} dangling track/via pieces left by the router")


def import_ses(path, ses):
    b = pcbnew.LoadBoard(path)
    if not pcbnew.ImportSpecctraSES(b, ses):
        sys.exit("Specctra SES import failed")
    b.Save(path)


STEPS = {"strip": strip_routing, "zones": set_zones, "info": board_info, "export": export_dsn,
         "import": import_ses, "lock": lock_routing, "unlock": unlock_routing, "strip_nets": strip_nets,
         "remove_items": remove_items}


def step(name, *a, quiet=False):
    """Run one pcbnew step in a fresh process: a second LoadBoard() in one process
    returns a broken SWIG object in KiCad 10."""
    r = run([PY, os.path.abspath(__file__), "--step", name, *a])
    out = "\n".join(l for l in (r.stdout + r.stderr).splitlines()
                    if l.strip() and "memory leak" not in l and "image handler" not in l
                    and "no destructor" not in l)
    if r.returncode != 0:
        sys.exit(f"step {name} failed:\n{out}")
    if out and not quiet:
        log(out)
    return out


# ------------------------------------------------------------------ DSN
def _sexpr_end(text, i):
    """Index just past the s-expression that opens at text[i] == '('."""
    depth, quoted = 0, False
    while i < len(text):
        c = text[i]
        if quoted:
            quoted = c != '"'
        elif c == '"':
            quoted = True
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    raise ValueError("unbalanced s-expression")


def hand_widths(text, per_mm, widths=None):
    """Return DSN text with net-class track widths set to the hand style:
    the default class routes at widths['signal']; power nets (is_power_net) route at
    widths['power'] or their class width if wider (power nets sitting in a signal
    class move to a new '<class>_power' class with the same via and clearance).
    Other signal classes keep their width, since someone set them on purpose."""
    widths = widths or HAND_WIDTHS
    out, pos = [], 0
    for m in re.finditer(r"\(class\s+", text):
        if m.start() < pos:
            continue
        end = _sexpr_end(text, m.start())
        block = text[m.start():end]
        c = block.index("(circuit")
        head, rest = block[:c], block[c:]
        toks = re.findall(r'"[^"]*"|[^\s()]+', head)[1:]   # drop the word 'class'
        name, nets = toks[0], toks[1:]
        wm = re.search(r"\(width\s+([\d.]+)\)", rest)
        cur = float(wm.group(1)) / per_mm if wm else 0.0
        power = [n for n in nets if is_power_net(n)]
        signal = [n for n in nets if not is_power_net(n)]

        def with_width(body, w):
            return re.sub(r"\(width\s+[\d.]+\)", f"(width {w * per_mm:.1f})", body, count=1)

        if nets and len(power) * 2 > len(nets):          # a power class
            new = with_width(block, max(cur, widths["power"]))
        else:
            sig_w = widths["signal"] if name.strip('"') in ("kicad_default", "Default") else cur
            if power:
                new = (f"(class {name} {' '.join(signal)}\n      " + with_width(rest, sig_w)
                       + f"\n    (class {name.strip(chr(34))}_power {' '.join(power)}\n      "
                       + with_width(rest, max(cur, widths["power"])))
            else:
                new = with_width(block, sig_w)
        out.append(text[pos:m.start()] + new)
        pos = end
    out.append(text[pos:])
    return "".join(out)


def layer_clearances(text, per_mm, clear):
    """Return DSN text with a (layer_rule LAYER (rule (clearance X))) in every net
    class, for each {layer: mm} in clear. Freerouting 2.5 reads layer_rule in a
    class into its per-layer clearance matrix, so this spaces copper on that layer
    only (e.g. B.Cu at the pour gap) while the other layer keeps the class clearance."""
    rule = "".join(f"\n      (layer_rule {l}\n        (rule\n          (clearance {mm * per_mm:.1f})\n        )\n      )"
                   for l, mm in clear.items())
    out, pos = [], 0
    for m in re.finditer(r"\(class\s+", text):
        if m.start() < pos:
            continue
        end = _sexpr_end(text, m.start())
        block = text[m.start():end]
        out.append(text[pos:m.start()] + block[:-1].rstrip() + rule + "\n    )")
        pos = end
    out.append(text[pos:])
    return "".join(out)


def edge_clearance(text, per_mm, mm):
    """Return DSN text whose board outline is moved inward so that Freerouting's
    clearance to it adds up to mm (the board's copper-to-edge rule) from the real edge.
    Freerouting keeps only the net-class clearance from the outline, so on
    16x2_lcd_s3 (edge rule 0.3 mm, classes 0.15/0.2 mm) it ran tracks 0.2-0.25 mm
    from the edge (2026-11-15). A (clearance_class ...) in (boundary ...) does not
    help: Freerouting builds the outline before it reads the net classes.
    The outline is inset by mm minus the smallest class clearance (miter offset of
    each vertex; fine for the rounded rectangles and mild notches of these boards)."""
    cl = [float(c) / per_mm for c in re.findall(r"\(rule\s+\(width\s+[\d.]+\)\s+\(clearance\s+([\d.]+)\)", text)]
    d = mm - (min(cl) if cl else 0.0)
    b = text.find("(boundary")
    if d <= 0 or b < 0:
        return text
    e = _sexpr_end(text, b)
    m = re.search(r"\(path\s+(\S+)\s+([\d.]+)\s+([-\d.\s]+)\)", text[b:e])
    if not m:
        return text
    v = [float(x) for x in m.group(3).split()]
    pts = []
    for x, y in zip(v[0::2], v[1::2]):
        if not pts or abs(x - pts[-1][0]) + abs(y - pts[-1][1]) > 1e-6:
            pts.append((x, y))
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts.pop()
    if len(pts) < 3:
        return text
    area = sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts)))
    s = 1.0 if area < 0 else -1.0      # inward normal side for this winding
    off = d * per_mm
    out = []
    n = len(pts)
    for i in range(n):
        (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[(i + 1) % n]

        def normal(ax, ay, bx, by):
            dx, dy = bx - ax, by - ay
            ln = (dx * dx + dy * dy) ** 0.5 or 1.0
            return (-dy / ln * s, dx / ln * s)
        n1, n2 = normal(x0, y0, x1, y1), normal(x1, y1, x2, y2)
        k = 1.0 + n1[0] * n2[0] + n1[1] * n2[1]
        k = max(k, 0.2)                # cap the miter at sharp corners
        out.append((x1 + off * (n1[0] + n2[0]) / k, y1 + off * (n1[1] + n2[1]) / k))
    out.append(out[0])
    path = f"(path {m.group(1)} {m.group(2)}  " + "  ".join(f"{x:.1f} {y:.1f}" for x, y in out) + ")"
    return text[:b] + text[b:b + m.start()] + path + text[b + m.end():]


def tune_dsn(dsn, spacing=None, keepouts=(), widths=None, layer_clear=None, edge=None):
    """Edit a KiCad-exported Specctra DSN in place to steer Freerouting toward
    pour-friendly routing. Rules only; Freerouting still draws every track.

    widths: {'signal': mm, 'power': mm} routes at the hand-style widths (hand_widths).

    spacing (mm): minimum gap between tracks and vias of different nets
      (Specctra clearance types wire_wire, wire_via, via_via; Freerouting 2.5 maps
      them onto its clearance matrix). Pad clearances stay at the net-class value,
      so fine-pitch pins can still be reached. Set it to the gap the ground pour
      needs (2 x zone clearance + zone min width) and the pour can flow between
      any two tracks/vias.
    keepouts: [(x_mm, y_mm, r_mm, layer_name)] round wire+via keepouts, used to
      hold a pour channel open at a dam while its nets are re-routed.

    Per-layer trace costs go in a separate rules file (write_rules): an
    (autoroute_settings ...) block inside the DSN stops Freerouting 2.5 from
    loading the rest of the design (it then routes nothing, with no warning).
    """
    text = open(dsn, encoding="utf-8").read()
    m = re.search(r"\(resolution\s+(\w+)\s+([\d.]+)\)", text)
    unit = m.group(1) if m else "um"
    per_mm = {"um": 1000.0, "mm": 1.0, "mil": 1000 / 25.4, "inch": 1 / 25.4}[unit]

    def u(mm):
        return f"{mm * per_mm:.1f}"

    if widths:
        text = hand_widths(text, per_mm, widths)
    if layer_clear:
        text = layer_clearances(text, per_mm, layer_clear)
    if edge:
        text = edge_clearance(text, per_mm, edge)
    if spacing:
        typed = "".join(f"\n        (clearance {u(spacing)} (type {t}))" for t in ("wire_wire", "wire_via", "via_via"))

        def bump(rule_match):
            body = rule_match.group(0)
            # keep the base clearance; append typed ones (only grow, never shrink)
            base = re.search(r"\(clearance\s+([\d.]+)\)", body)
            if base and float(base.group(1)) >= spacing * per_mm:
                return body
            return re.sub(r"(\(clearance\s+[\d.]+\))", r"\1" + typed, body, count=1)

        text = re.sub(r"\(rule\s*\n?\s*\(width\s+[\d.]+\)\s*\(clearance\s+[\d.]+\)", bump, text)
    if keepouts:
        ko = []
        for x, y, r, layer in keepouts:
            for kind in ("wire_keepout", "via_keepout"):
                ko.append(f"    ({kind} \"pour_channel\" (circle {layer} {u(2 * r)} {u(x)} {u(-y)}))")
        text = re.sub(r"(\n\s*\(via\s+\"Via)", "\n" + "\n".join(ko) + r"\1", text, count=1)
    with open(dsn, "w", encoding="utf-8") as fh:
        fh.write(text)


def write_rules(dsn, layer_costs):
    """Write a Freerouting rules file (for -dr) next to dsn that sets each listed
    layer's trace cost, the same in every direction. Returns its path, or None
    if no listed layer is in the DSN. Freerouting 2.5 honours the layer rules from
    this file (it logs "Layer Costs (Preferred / Against)") and then skips its own
    horizontal/vertical assignment. Rules-file settings rank below the command
    line, so only layer rules go here."""
    text = open(dsn, encoding="utf-8").read()
    layers = re.findall(r"\(layer\s+\"?([^\s\")]+)\"?\s*\n?\s*\(type\s+signal\)", text)
    rules = [(l, float(layer_costs[l])) for l in layers if l in layer_costs]
    if not rules:
        return None
    stem = os.path.splitext(dsn)[0]
    body = "".join(
        f"    (layer_rule {l}\n      (active on)\n      (preferred_direction {'horizontal' if i % 2 == 0 else 'vertical'})\n"
        f"      (preferred_direction_trace_costs {c:g})\n      (against_preferred_direction_trace_costs {c:g})\n    )\n"
        for i, (l, c) in enumerate(rules))
    path = stem + ".rules"
    with open(path, "w", encoding="utf-8") as fh:
        # the design name must be the DSN file's stem
        fh.write(f"(rules PCB {os.path.basename(stem)}\n  (autoroute_settings\n    (autoroute on)\n"
                 f"    (postroute on)\n    (vias on)\n{body}  )\n)\n")
    return path


# ------------------------------------------------------------------ checks
def drc(path, rpt, env, parity=False, save=True):
    cmd = [CLI, "pcb", "drc", "--refill-zones", "--format", "json", "-o", rpt]
    if save:
        cmd.append("--save-board")
    if parity:
        cmd.append("--schematic-parity")
    run(cmd + [path], env=env)
    r = json.load(open(rpt, encoding="utf-8"))
    live = lambda items: [v for v in items if not v.get("excluded")]  # noqa: E731
    return {
        "violations": live(r.get("violations", [])),
        "unconnected": live(r.get("unconnected_items", [])),
        "parity": live(r.get("schematic_parity", [])),
        "excluded": sum(1 for k in ("violations", "unconnected_items", "schematic_parity")
                        for v in r.get(k, []) if v.get("excluded")),
    }


def erc(sch, rpt, env):
    run([CLI, "sch", "erc", "--format", "json", "-o", rpt, sch], env=env)
    r = json.load(open(rpt, encoding="utf-8"))
    vs = [v for s in r.get("sheets", []) for v in s.get("violations", []) if not v.get("excluded")]
    return vs


def pour(path, pattern, out_json):
    r = run([PY, os.path.join(TOOLS, "pour_check.py"), path, "--net-pattern", pattern, "--json", out_json])
    try:
        rep = json.load(open(out_json, encoding="utf-8"))
    except (OSError, ValueError):
        sys.exit(f"pour_check failed:\n{r.stdout}\n{r.stderr}")
    rep["text"] = r.stdout.strip()
    return rep


def tally(items):
    out = {}
    for v in items:
        out[v["type"]] = out.get(v["type"], 0) + 1
    return ", ".join(f"{k} x{n}" for k, n in sorted(out.items())) or "none"


def _crumb(item):
    """A track piece under 10 um long (DRC prints 'length 0.0005 mm'): debris that
    Freerouting's neck-down leaves at a pad, flagged as track_width."""
    m = re.search(r"\blength ([\d.]+) mm", item.get("description", ""))
    return m is not None and float(m.group(1)) < 0.01


def clean_dangling(board, stem, env):
    """Freerouting sometimes leaves a via or track stub connected at one end only,
    or a near-zero-length necked-down crumb at a pad. Delete those (DRC
    via_dangling / track_dangling, and track_width on a piece under 10 um), never
    anything else; the stitch loop's DRC then confirms nothing came unconnected."""
    lines = []
    for _ in range(3):
        res = drc(board, stem + "-drc.json", env, save=False)
        ids = [i["uuid"] for v in res["violations"] if v["type"] in ("via_dangling", "track_dangling")
               for i in v["items"] if i.get("uuid")]
        ids += [i["uuid"] for v in res["violations"] if v["type"] == "track_width"
                for i in v["items"] if i.get("uuid") and _crumb(i)]
        if not ids:
            break
        f = stem + "-dangling.txt"
        open(f, "w", encoding="utf-8").write("\n".join(ids))
        lines.append(step("remove_items", board, f, quiet=True))
        os.remove(f)
    return lines


def stitch_loop(board, stem, env, pattern, rounds=3):
    """Refill, then stitch cut-off pieces and islands until nothing more is placed."""
    lines = clean_dangling(board, stem, env)
    res = drc(board, stem + "-drc.json", env)
    for _ in range(rounds):
        r = run([PY, os.path.join(TOOLS, "gnd_via_place.py"), board, "--stitch", "--net-pattern", pattern])
        lines += [l.strip() for l in r.stdout.strip().splitlines() if l.strip()]
        if "wrote" not in r.stdout:
            break
        res = drc(board, stem + "-drc.json", env)
    return res, lines


def evaluate(board, stem, env, pattern, res=None):
    """DRC (already refilled) + pour check -> metrics and a sortable score."""
    if res is None:
        res = drc(board, stem + "-drc.json", env)
    p = pour(board, pattern, stem + "-pour.json")
    text = open(board, encoding="utf-8").read()
    vias = len(re.findall(r"^\s*\(via\s*$", text, re.M))
    # signal/power track length on B.Cu (mm), the number --style top tries to keep low
    net_re = re.compile(pattern, re.I)
    bcu = 0.0
    for s in re.finditer(r"\(segment\s+\(start ([-\d.]+) ([-\d.]+)\)\s+\(end ([-\d.]+) ([-\d.]+)\)"
                         r"\s+\(width [\d.]+\)\s+\(layer \"B\.Cu\"\)\s+\(net \"([^\"]*)\"\)", text):
        if not net_re.search(s.group(5)):
            x1, y1, x2, y2 = map(float, s.groups()[:4])
            bcu += ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
    m = dict(unconnected=len(res["unconnected"]), violations=len(res["violations"]),
             vtypes=tally(res["violations"]), lost=p["lost_count"], unreached=p["unreached_mm2"],
             dam_area=p["fixable_dam_area"], dams=p["fixable_dams"], reach=p["reach"], vias=vias,
             bcu_mm=round(bcu, 1))
    m["score"] = [m["unconnected"], m["violations"], m["lost"],
                  round(m["unreached"] + 0.1 * m["dam_area"], 1), vias]
    return m, p


# ------------------------------------------------------------------ routing
def neck_um(info):
    """Neck-down width for Freerouting. It necks tracks to this width, then trims
    some pieces to 3/4 of their width (0.15 -> 0.1124, 0.25 -> 0.1874, 0.5 -> 0.375 mm
    seen in its SES files, 2026-11-14), so the floor is min track / 0.75; at the
    board's minimum itself the 3/4 pieces fail DRC track_width."""
    return -(-info["min_track_um"] // 0.75)


def route_once(board, cfg, fr, args, info, env):
    """Route the (already stripped) board with one variant, stitch, evaluate.
    Works in place on `board`. Returns (metrics, pour report, stitch lines)."""
    stem = os.path.splitext(board)[0]
    dsn, ses = stem + ".dsn", stem + ".ses"
    fr_extra = [f"--router.autorouter.max_passes={args.passes}", "--gui.enabled=false",
                f"--router.neck_width_um={neck_um(info):.0f}"]
    if cfg.get("via_cost"):
        fr_extra.append(f"--router.scoring.via_costs={cfg['via_cost']}")
    if cfg.get("fanout") is False:
        fr_extra.append("--router.fanout.enabled=false")
    # Freerouting's optimizer defaults to one thread per CPU in every job; with
    # --jobs runs at once that oversubscribed a 48-thread machine and two of four
    # jobs died or hung in the optimizer (2026-11-14). Share the CPUs out.
    threads = max(1, (os.cpu_count() or 4) // max(1, getattr(args, "jobs", 1)) - 1)
    fr_extra.append(f"--router.optimizer.max_threads={threads}")
    fr_extra += [f"--{k}={v}" for k, v in cfg.get("fr", {}).items()]

    def freeroute(spacing=None, keepouts=(), layer_clear=True, cost_cap=None):
        step("export", board, dsn, quiet=True)
        lc = {l: (info["pour_gap"] + 0.01 if v == "pour" else float(v))
              for l, v in (cfg.get("layer_clearance") or {}).items()} if layer_clear else None
        tune_dsn(dsn, spacing=spacing, keepouts=keepouts, widths=HAND_WIDTHS if cfg.get("widths") else None,
                 layer_clear=lc, edge=info.get("edge_clear"))
        costs = cfg.get("layer_costs")
        if costs and cost_cap:
            costs = {l: min(c, cost_cap) for l, c in costs.items()}
        rules = write_rules(dsn, costs) if costs else None
        if os.path.exists(ses):
            os.remove(ses)
        r = run(fr + ["-de", dsn, "-do", ses] + (["-dr", rules] if rules else []) + fr_extra,
                timeout=getattr(args, "fr_timeout", 30) * 60 or None)
        if r.returncode == -9:  # a hung Freerouting run; any SES it left is partial
            if os.path.exists(ses):
                os.remove(ses)
            return False
        if not os.path.exists(ses):
            return False
        step("import", board, ses, quiet=True)
        return True

    spacing = info["pour_gap"] + 0.01 if cfg.get("spacing") else None
    ok = freeroute(spacing=spacing, keepouts=cfg.get("keepouts", ()))
    if ok and (spacing or cfg.get("layer_clearance")):
        # stage 2: finish what the spaced pass could not (pour spacing, or the wider
        # B.Cu clearance of --style top) at plain clearance, stage 1 held fixed
        res = drc(board, stem + "-drc.json", env, save=False)
        if res["unconnected"]:
            lst = stem + "-locked.txt"
            step("lock", board, lst, quiet=True)
            # a leftover net may take a short B.Cu hop at plain clearance; at the
            # full --style top cost Freerouting sent one round the whole board edge
            ok = freeroute(keepouts=cfg.get("keepouts", ()), layer_clear=False,
                           cost_cap=6.0 if cfg.get("layer_clearance") else None)
            step("unlock", board, lst, quiet=True)
            os.remove(lst)
    if not ok:
        return None, None, ["Freerouting produced no SES or ran past --fr-timeout "
                            "(see %LOCALAPPDATA%/freerouting/logs)"]
    res, lines = stitch_loop(board, stem, env, args.net_pattern)
    m, p = evaluate(board, stem, env, args.net_pattern, res)
    return m, p, lines


def copy_project(src_board, dest_dir):
    """Copy the board's cad_files folder (without backups/history) to dest_dir."""
    src = os.path.dirname(src_board)
    shutil.copytree(src, dest_dir, ignore=shutil.ignore_patterns(
        "*-backups", ".history", "*.lck", "*.dsn", "*.ses", "*-drc.*", "*-erc.*", "*-pour.*"))
    return os.path.join(dest_dir, os.path.basename(src_board))


def variant_main(argv):
    """--variant K BOARD ...: route a scratch copy with variant K; print RESULT json."""
    ap = argparse.ArgumentParser()
    ap.add_argument("k", type=int)
    ap.add_argument("board")
    ap.add_argument("--passes", type=int, default=20)
    ap.add_argument("--fr-timeout", type=float, default=30)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--net-pattern", default="GND")
    ap.add_argument("--fr", required=True)
    ap.add_argument("--info", required=True)
    args = ap.parse_args(argv)
    env = dict(os.environ)
    m, p, lines = route_once(args.board, VARIANTS[args.k], json.loads(args.fr), args, json.loads(args.info), env)
    print("RESULT " + json.dumps({"metrics": m, "stitch": lines}))
    return 0


def variant_indices(args):
    """Indices into VARIANTS for this run: --variants names (any style), else the
    first --tries of the --style set."""
    pool = [i for i, v in enumerate(VARIANTS) if v.get("style") == args.style]
    if args.variants:
        names = [v["name"] for v in VARIANTS]
        want = [n.strip() for n in args.variants.split(",") if n.strip()]
        if want == ["all"]:
            return pool
        bad = [n for n in want if n not in names]
        if bad:
            sys.exit(f"unknown variant(s) {', '.join(bad)}; known: {', '.join(names)}")
        return [names.index(n) for n in want]
    return pool[:max(1, min(args.tries, len(pool)))]


def try_variants(board, fr, args, info, env, work):
    idx = variant_indices(args)
    n = len(idx)
    jobs = []
    for k in idx:
        d = os.path.join(work, f"v{k}")
        jobs.append((k, copy_project(board, d)))

    def go(job):
        k, b = job
        r = run([PY, os.path.abspath(__file__), "--variant", str(k), b, "--passes", str(args.passes),
                 "--fr-timeout", str(args.fr_timeout), "--jobs", str(min(len(idx), args.jobs)),
                 "--net-pattern", args.net_pattern, "--fr", json.dumps(fr), "--info", json.dumps(info)], env=env)
        line = [l for l in r.stdout.splitlines() if l.startswith("RESULT ")]
        if not line:
            return k, b, None, [r.stdout[-500:] + r.stderr[-500:]]
        out = json.loads(line[-1][7:])
        return k, b, out["metrics"], out["stitch"]

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(n, args.jobs))) as ex:
        results = list(ex.map(go, jobs))
    best = None
    for k, b, m, lines in results:
        name = VARIANTS[k]["name"]
        if m is None:
            log(f"  variant {name}: failed ({' '.join(lines)[:200]})")
            continue
        log(f"  variant {name:<24} unrouted {m['unconnected']}, DRC {m['violations']} ({m['vtypes']}), "
            f"lost pieces {m['lost']}, "
            f"pour reach {', '.join(f'{v:.1f}%' for v in m['reach'].values())}, "
            f"fixable dams {m['dams']} ({m['dam_area']:.0f} mm2), vias {m['vias']}, "
            f"B.Cu track {m.get('bcu_mm', 0):.0f} mm")
        if best is None or m["score"] < best[2]["score"]:
            best = (k, b, m, lines)
    return best


def repair_targets(report, need):
    """What a local re-route could fix, most valuable first:
    - lost pieces (islands with no room for a via) fenced in by movable nets:
      re-route the fence nets with the pour spacing rule;
    - fixable dams: re-route the nets forming the gap, with a keepout holding it open."""
    out = []
    for n in report["nets"]:
        for f in n["lost"]:
            if f.get("fence"):
                out.append(dict(key=("lost", f["layer"], round(f["x"]), round(f["y"])), nets=f["fence"],
                                keepouts=[], spacing=True, value=1000 + f["area"],
                                label=f"{f['area']:.0f} mm2 {f['kind']} {f['layer']} ({f['x']:.1f}, {f['y']:.1f}) "
                                      f"fenced by {'/'.join(f['fence'])}"))
        for d in n["dams"]:
            if d["fixable"] and d["movable_nets"]:
                # keepouts only: with the DSN spacing rule Freerouting necks tracks below
                # the board minimum when it squeezes past the locked copper
                out.append(dict(key=("dam", d["layer"], round(d["x"], 1), round(d["y"], 1)),
                                nets=d["movable_nets"], keepouts=[_keepout(d, need)], spacing=False,
                                value=d["behind"],
                                label=f"dam {d['layer']} ({d['x']:.1f}, {d['y']:.1f}) {'/'.join(d['movable_nets'])}"))
    out.sort(key=lambda t: -t["value"])
    return out


def repair_pour(board, fr, args, info, env, work, metrics, report, base_cfg=None):
    """Re-route only the nets that fence in lost pour or form fixable dams; keep a
    trial only if the board stays fully routed, DRC is no worse and the score improves.
    base_cfg: the kept variant, whose Freerouting settings the re-routes reuse."""
    base = {k: v for k, v in (base_cfg or {}).items() if k not in ("name", "spacing", "keepouts")}
    stem = os.path.splitext(board)[0]
    tried = set()
    n_trial = 0
    for rnd in range(args.repair_rounds):
        targets = [t for t in repair_targets(report, info["pour_gap"]) if t["key"] not in tried]
        if not targets:
            break
        # one batch of targets whose nets don't overlap; if it fails, each alone
        batch, used = [], set()
        for t in targets:
            if not used & set(t["nets"]):
                batch.append(t)
                used |= set(t["nets"])
        attempts = [batch] + ([[t] for t in batch] if len(batch) > 1 else [])
        for group in attempts:
            n_trial += 1
            d0 = os.path.join(work, f"repair{n_trial}")
            trial = copy_project(board, d0)
            nets = sorted({n for t in group for n in t["nets"]})
            netfile = os.path.join(d0, "nets.txt")
            open(netfile, "w", encoding="utf-8").write("\n".join(nets))
            step("strip_nets", trial, netfile, quiet=True)
            lst = os.path.join(d0, "locked.txt")
            step("lock", trial, lst, quiet=True)
            cfg = dict(base, keepouts=[k for t in group for k in t["keepouts"]],
                       spacing=any(t["spacing"] for t in group))
            m, p, _ = route_once(trial, cfg, fr, args, info, env)
            step("unlock", trial, lst, quiet=True)
            if m is not None:
                # locked copper counts as fixed in the pour check; re-evaluate unlocked
                m, p = evaluate(trial, os.path.splitext(trial)[0], env, args.net_pattern)
            where = "; ".join(t["label"] for t in group)
            if m is not None and m["score"] < metrics["score"] and m["unconnected"] == 0 \
                    and m["violations"] <= metrics["violations"]:
                log(f"  repair kept: {where} -> lost pieces {metrics['lost']} -> {m['lost']}, "
                    f"fixable dams {metrics['dams']} -> {m['dams']}, "
                    f"unreached {metrics['unreached']:.0f} -> {m['unreached']:.0f} mm2")
                shutil.copy(trial, board)
                metrics, report = m, p
                break  # new routing, new targets: next round starts from the fresh report
            why = "no SES" if m is None else (
                f"unrouted {m['unconnected']}, DRC {m['violations']} ({m['vtypes']}), lost {m['lost']}, "
                f"dams {m['dams']}, unreached {m['unreached']:.0f} mm2")
            log(f"  repair rejected: {where} ({why})")
            if len(group) == 1:
                tried.add(group[0]["key"])
    drc(board, stem + "-drc.json", env)  # fresh zone fills in the kept board
    return metrics, report


def _keepout(dam, need):
    """Keepout circle that holds a dam's gap open: centred on the fixed side's
    nearest point when one side can't move (radius = the needed gap, less the
    track-to-keepout clearance Freerouting adds), else on the gap's middle."""
    fixed = [s for s in dam["sides"] if not s["movable"]]
    if fixed:
        return (fixed[0]["x"], fixed[0]["y"], max(0.1, need - 0.1), dam["layer"])
    xs = [s["x"] for s in dam["sides"]] or [dam["x"]]
    ys = [s["y"] for s in dam["sides"]] or [dam["y"]]
    return (sum(xs) / len(xs), sum(ys) / len(ys), max(0.1, need / 2), dam["layer"])


# ------------------------------------------------------------------ main
def main():
    if len(sys.argv) > 2 and sys.argv[1] == "--step":
        STEPS[sys.argv[2]](*sys.argv[3:])
        return 0
    if len(sys.argv) > 2 and sys.argv[1] == "--variant":
        return variant_main(sys.argv[2:])
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("board")
    ap.add_argument("--from-scratch", action="store_true", help="rip up unlocked routing first")
    ap.add_argument("--passes", type=int, default=20, help="Freerouting max passes (default 20)")
    ap.add_argument("--fr-timeout", type=float, default=30,
                    help="minutes one Freerouting run may take before it is killed and that variant "
                         "counts as failed (default 30; 0 = no limit)")
    ap.add_argument("--style", choices=("hand", "top", "pour"), default="hand",
                    help="variant set: hand = the user's hand-routed style (F.Cu bundles at 0.2 mm, "
                         "power 0.5 mm, B.Cu for short crossings; default); top = F.Cu first, B.Cu "
                         "10-30x dearer and spaced for the pour, only to cross; pour = space every "
                         "track for the ground pour")
    ap.add_argument("--tries", type=int, default=4, help="routing variants to try in parallel (default 4)")
    ap.add_argument("--variants", help="comma-separated variant names to try instead of the first --tries "
                                       f"('all' for every one): {', '.join(v['name'] for v in VARIANTS)}")
    ap.add_argument("--jobs", type=int, default=4, help="variants routed at once (default 4; each is a "
                                                        "Freerouting process)")
    ap.add_argument("--batches", type=int, default=2,
                    help="most variant batches to run; another batch runs only while no variant is "
                         "fully routed and DRC clean (default 2)")
    ap.add_argument("--repair-rounds", type=int, default=4, help="pour repair rounds (0 = off)")
    ap.add_argument("--zone-clearance", type=float, default=0.2, help="ground zone clearance, mm (default 0.2)")
    ap.add_argument("--zone-min-width", type=float, default=0.15, help="ground zone min width, mm (default 0.15)")
    ap.add_argument("--keep-zones", action="store_true", help="leave ground zone settings alone")
    ap.add_argument("--libs", help="folder with stock KiCad footprints/ symbols/ 3dmodels/")
    ap.add_argument("--freerouting", help="freerouting .jar or .exe to use")
    ap.add_argument("--net-pattern", default="GND")
    ap.add_argument("--keep-work", action="store_true", help="keep the scratch copies (variants, repair trials)")
    ap.add_argument("--no-catalog", action="store_true",
                    help="don't rebuild the board's What's Here page (whats_here/site) after the run")
    args = ap.parse_args()

    board = os.path.abspath(args.board)
    stem = os.path.splitext(board)[0]
    env = dict(os.environ)
    if args.libs:
        for sub, var in (("footprints", "KICAD10_FOOTPRINT_DIR"), ("symbols", "KICAD10_SYMBOL_DIR"),
                         ("3dmodels", "KICAD10_3DMODEL_DIR")):
            if os.path.isdir(os.path.join(args.libs, sub)):
                env[var] = os.path.abspath(os.path.join(args.libs, sub))
        os.environ.update({k: v for k, v in env.items() if k.startswith("KICAD10_")})

    fr = find_freerouting(args.freerouting)
    if not preflight(board, fr):
        return 2

    if args.from_scratch:
        step("strip", board, args.net_pattern)
    if not args.keep_zones:
        step("zones", board, args.net_pattern, str(args.zone_clearance), str(args.zone_min_width))
    info = json.loads(step("info", board, args.net_pattern, quiet=True).split("INFO ", 1)[1].splitlines()[0])
    log(f"pour needs a {info['pour_gap']:.2f} mm gap; Freerouting neck-down floor {neck_um(info):.0f} um "
        f"(min track {info['min_track_um']:.0f} um / 0.75)")

    log("-- ground-pad vias")
    r = run([PY, os.path.join(TOOLS, "gnd_via_place.py"), board, "--net-pattern", args.net_pattern])
    log(r.stdout.strip().splitlines()[0] if r.stdout.strip() else r.stderr.strip())
    for line in r.stdout.splitlines():
        if "NO ROOM" in line or line.startswith("wrote"):
            log(line)

    work = tempfile.mkdtemp(prefix="route_board_")
    try:
        best = None
        for batch in range(max(1, args.batches)):
            log(f"-- Freerouting: {len(variant_indices(args))} variant(s) in parallel"
                + (f" (batch {batch + 1}: no clean variant yet)" if batch else ""))
            got = try_variants(board, fr, args, info, env, os.path.join(work, f"b{batch}"))
            if got and (best is None or got[2]["score"] < best[2]["score"]):
                best = got
            # Freerouting is not deterministic: another batch can fix a DRC error or a gap
            if best and best[2]["unconnected"] == 0 and best[2]["violations"] == 0:
                break
        if best is None:
            log("no variant produced a routed board (see %LOCALAPPDATA%/freerouting/logs)")
            return 1
        k, b, metrics, lines = best
        log(f"kept variant: {VARIANTS[k]['name']}")
        for line in lines:
            if "stitched" in line or "no room" in line or "NO SPOT" in line:
                log("  " + line)
        shutil.copy(b, board)
        report = json.load(open(os.path.splitext(b)[0] + "-pour.json", encoding="utf-8"))

        if args.repair_rounds and repair_targets(report, info["pour_gap"]):
            log(f"-- pour repair ({metrics['lost']} lost pieces, {metrics['dams']} fixable dams "
                f"with {metrics['dam_area']:.0f} mm2 behind them)")
            metrics, report = repair_pour(board, fr, args, info, env, work, metrics, report, VARIANTS[k])
    finally:
        if args.keep_work:
            log(f"scratch copies kept in {work}")
        else:
            shutil.rmtree(work, ignore_errors=True)

    log("-- final checks")
    res = drc(board, stem + "-drc.json", env, parity=True)
    sch = stem + ".kicad_sch"
    erc_v = erc(sch, stem + "-erc.json", env) if os.path.exists(sch) else []
    g = run([PY, os.path.join(TOOLS, "gnd_via_check.py"), board, "--net-pattern", args.net_pattern])
    p = pour(board, args.net_pattern, stem + "-pour.json")

    log("")
    log(f"DRC violations : {len(res['violations'])}  ({tally(res['violations'])})")
    log(f"Unconnected    : {len(res['unconnected'])}")
    log(f"Parity issues  : {len(res['parity'])}  ({tally(res['parity'])})")
    log(f"Excluded (DRC) : {res['excluded']}")
    log(f"ERC            : {len(erc_v)}  ({tally(erc_v)})")
    log(f"Ground vias    : {g.stdout.strip().splitlines()[0] if g.stdout.strip() else g.stderr.strip()}")
    for line in g.stdout.strip().splitlines()[1:]:
        log("   " + line.strip())
    log("Pour           : " + (p["text"].splitlines()[0] if p.get("text") else "?"))
    for line in p.get("text", "").splitlines()[1:]:
        log("   " + line.strip())
    clean = not (res["violations"] or res["unconnected"] or res["parity"] or erc_v or g.returncode
                 or p["lost_count"])
    if not args.no_catalog:
        refresh_catalog(board)
    log("RESULT: " + ("CLEAN" if clean else "NOT CLEAN"))
    return 0 if clean else 1


if __name__ == "__main__":
    sys.exit(main())
