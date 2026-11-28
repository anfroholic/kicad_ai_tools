# PCB routing rules for AI agents (KiCad)

Paste this into your project's `CLAUDE.md` / `AGENTS.md`. It assumes the kit's
scripts live in `tools/` and boards in `<board>/<board>.kicad_pcb` (adjust paths
to your layout). Run every script with **KiCad's bundled Python**.

## PCB routing policy

Do NOT hand-route traces. Never write `(segment ...)`, `(arc ...)` or `(via ...)`
entries into `.kicad_pcb` files with coordinates you computed yourself, and never
place tracks through the pcbnew Python API using geometry you chose. LLM-placed
routing produces clearance violations and poor paths. The one exception is
ground vias placed by `tools/gnd_via_place.py`, at ground pads and with
`--stitch` (see below). No other vias.

### Your job (do these)
- Check that the netlist/schematic matches the board (no missing or orphaned
  nets, footprints match symbols). `kicad-cli pcb drc --schematic-parity`
  covers this.
- Handle component placement intent when asked (grouping, orientation,
  keepouts, connector/edge constraints).
- Set up net classes (track width, clearance, via size) and design rules
  before routing.
- Define keepout/rule areas and zones as needed.
- Drive Freerouting and the check scripts, and report the results honestly.

## Ground via at every ground pad

Every SMD pad on a ground net (any net whose name contains `GND`) needs a via on
the same net right next to it. Freerouting treats the pours as planes and never
adds these, so they must be planned for.

- **Via:** 0.6 mm pad / 0.3 mm drill, F.Cu to B.Cu, same net as the pad.
- **On a thermal spoke:** when the pad joins the pour through a thermal relief,
  the via sits on one of the relief's spokes, not just near the pad. That means
  the via centre is within half a spoke width of the spoke's centre line, and
  the via's copper edge is no further from the pad edge than the thermal gap
  plus 0.2 mm. With 0.3 mm gap and 0.4 mm spokes that is 0.5 mm, so the spoke
  runs straight from the pad into the via. Spokes run from the pad centre along
  the pad's axes (or at its spoke angle), so on a long pad the via goes at the
  middle of a side or at an end, not at a corner.
- **No spokes:** a pad with a solid zone connection needs the via's copper edge
  within 1.0 mm of the pad edge, or within 0.5 mm for 2-pad capacitors (`C*`).
- **Sharing:** adjacent ground pins of one part may share a via that passes
  for each pin.
- **Counts as a via:** plated through-hole pads on the same net, including THT
  pins and thermal vias inside a footprint.
- **Exceptions:** list them in `gnd_via_ignore.txt` next to the board (`REF` or
  `REF:PAD`, one per line), with a `#` comment giving the reason. Examples: RF
  ground copied from a vendor reference layout, a pad under a shield can.

### When
1. **Placement:** leave room for a via beside every ground pad, on the pad's
   side away from signal fan-out. If there's no room for one, say so during
   placement.
2. **Before routing:** `python tools/gnd_via_place.py <board>.kicad_pcb`
   (`--dry-run` to preview). It places the vias on the spokes, checks
   clearance, and locks them so Freerouting routes around them. Re-running is
   safe. Exit 1 lists pads with no legal spot: move parts, or flag them. Run
   DRC once to confirm the new vias added no violations.
3. **After routing and a zone refill:** `python tools/gnd_via_place.py <board> --stitch`.
   Routing can cut a piece of ground pour off from the main ground. This mode
   finds those pieces and places one locked, clearance-checked via where each
   overlaps main ground on the other layer. Then refill zones and re-run DRC.
4. **Check:** `python tools/gnd_via_check.py <board>.kicad_pcb` (exit 1 = pads
   missing a via).
5. **Failures:** report every failing pad. Fix by moving parts and re-routing,
   or flag them for a human to add in KiCad. Never hand-place a via to fix one.

## Ground pour reaches everywhere

The ground pour should reach every part of the board that can hold copper. Pour
can only pass between two pieces of other-net copper if the gap is at least
**2 x zone clearance + zone minimum width**. A narrower gap passes DRC but dams
the pour; a via placed beside a track is the typical case. Pour that is fenced
in on all sides becomes an island, and **KiCad deletes it without a warning**.

- **Zone settings:** ground zones use 0.2 mm clearance and 0.15 mm minimum
  width, so the pour passes any gap of 0.55 mm or more. `route_board.py` sets
  them; `--keep-zones` opts out.
- **Islands:** `gnd_via_place.py --stitch` also joins islands KiCad would
  delete, with one via where the island overlaps main ground on the other layer.
  It skips islands under 1 mm².
- **Dams:** `tools/pour_check.py` lists each dam with the two copper items
  forming it, the gap and the area behind it.
  - A dam with a track or via on one side is *fixable*: `route_board.py` rips
    up just those nets, holds the gap open with a temporary keepout in the DSN,
    and re-routes. It keeps the result only if the pour improves.
  - A dam between two pads is a placement issue. Report it; don't try to route
    around it.
- **Check:** `python tools/pour_check.py <board>.kicad_pcb`. It reports *reach*
  (share of pourable area the main ground actually covers, per layer). Exit 1 =
  some ground piece of 2 mm² or more isn't joined to main ground. `--svg map.svg`
  draws main ground green, deleted islands red, dams circled.

## Routing style

Route like a human's hand-routed boards. These numbers come from measuring 45
hand-routed two-layer boards against Freerouting's default output on the same
designs. **Re-measure with your own boards** (`tools/style_check.py`) if your
style differs.

| | Hand-routed (median) | Freerouting default |
|---|---|---|
| Signal + power track on F.Cu | 87% (90% of boards ≥ 79%) | 53% |
| Side-by-side track packed at the 0.15 mm clearance gap | 62% | 14% |
| Bends that turn 45° | 96%, no arcs, no off-angle runs | 87% |
| B.Cu length per signal net that uses B.Cu | 8.5 mm | 25 mm |
| Signal vias per signal net | 0.77 | 1.33 |
| Signal / power width | 0.2 mm / 0.5 mm | 0.25 / 0.4-1.0 mm |
| Route length vs. straight pad-to-pad (MST) | 1.19x | 1.18x |

Note the last row: the router's paths were *not* less direct. The difference is
layer use, bundling and pin order.

What that means when routing:
- **F.Cu carries the routing.** B.Cu stays a near-solid ground plane. A signal
  goes to B.Cu only for a short hop under something it must cross, a few mm.
  Power runs on F.Cu too.
- **Bundles.** Signals that travel together (a data bus, a row of buttons) run
  side by side at plain clearance: 0.2 mm tracks, 0.15 mm gaps, 45° bends
  together. The pour goes around a bundle, not between its tracks. Freerouting
  does not pack tracks by itself (it leaves 0.2-0.5 mm gaps), so expect to
  steer it with keepouts and staged routing.
- **Widths:** signals 0.2 mm (0.15 mm only at fine-pitch pins); +3V3, +5V, VBUS,
  PWR 0.5 mm; high-current rails 1.2 mm or wider, or a copper zone.
- **Vias:** 0.8/0.4 mm. 0.6/0.3 mm only where 0.8 doesn't fit (between
  connector rows).
- **Ground:** pours on both layers. Hand-routed boards had about 230 ground
  vias each: about 90 at pads (often several per pad), the rest stitching open
  pour, loosely every 5-10 mm, and in tight clusters where the pour narrows.
- **Pin order follows the layout.** When a bundle would have to cross itself to
  reach a connector or MCU, check the pin assignment before fighting the
  router. Point out a pin swap that would let it run straight; that's a
  schematic change for the human to make.

How the tools apply it:
- `route_board.py --style hand` (default): signals 0.2 mm, power 0.5 mm
  (rewritten in the DSN only; net classes are left alone). B.Cu costs 2-4x F.Cu,
  via cost 100-250, fan-out off, no pour spacing.
- `route_board.py --style top`: F.Cu first, B.Cu only to cross. B.Cu costs
  10-30x F.Cu, and on B.Cu only, every signal/power track and via keeps the pour
  gap (0.55 mm) from other copper, so the ground plane flows around each hop.
  F.Cu keeps plain clearance so bundles still pack. Connections the spaced pass
  can't finish get a second pass at plain clearance with B.Cu capped at 6x;
  otherwise Freerouting sends a leftover net around the whole board edge. On a
  16x2 LCD board, `top-B15` was best: fully routed, DRC clean, 92% F.Cu, 45%
  bundled, B.Cu track cut from 217 to 121 mm. It cost a few more vias.
- `route_board.py --style pour`: older variants that space every track 0.55 mm
  apart for the pour. That breaks up bundles.
- Every style shrinks the DSN board outline by (copper-to-edge rule − smallest
  class clearance), because Freerouting keeps only the class clearance from the
  outline.
- `python tools/style_check.py <board>.kicad_pcb` measures a board against the
  table, with thresholds that 90% of the hand-routed boards meet. Exit 1 = some
  target missed. Include its output in the routing summary.
- On a dense board, route in stages: the bus first, restricted to F.Cu, then the
  rest. Use rectangular keepouts that leave a crossing box for the B.Cu hops.
  (Not automated in `route_board.py` yet.)

## Freerouting gotchas (learned the hard way)

- **Never add an `(autoroute_settings ...)` block to the DSN.** Freerouting 2.5
  then silently stops loading the design and routes nothing. Put per-layer trace
  costs in a separate rules file passed with `-dr`. Other settings go on the
  command line as `--router.<section>.<key>=value`; unknown keys only log a
  warning.
- **Neck-down:** set `--router.neck_width_um` to the board's minimum track
  width / 0.75. The default neck-down causes track_width DRC errors, and
  Freerouting trims some necked pieces to 3/4 width, so a floor at the minimum
  itself still fails.
- **Threads and timeouts:** set `--router.optimizer.max_threads` to CPU count /
  parallel jobs, and put a timeout (30 min) on every run. With four jobs each
  starting a thread per CPU, two of four runs died or hung in the optimizer.
- **Via cost:** `--router.scoring.via_costs`.
- **Typed spacing** (`wire_wire`, `wire_via`, `via_via` in the DSN) set to the
  pour gap keeps room for pour but breaks up bundles. Use it only on B.Cu or in
  the pour style.
- **Board outline:** `(clearance_class ...)` inside `(boundary ...)` doesn't
  work, because Freerouting builds the outline before it reads net classes.
  Shrink the outline instead.
- **Locked items:** lock vias/tracks you want kept (ground vias, stitching)
  before export. The DSN marks them fixed and Freerouting routes around them.
- **Not deterministic:** run several variants and keep the best (fewest
  unrouted, then DRC, then pour reach and dams).
- Padless footprints (logos, art) can confuse the export; `route_board.py`
  drops them from the DSN in memory only.

## Preflight (every routing session)

Don't assume install paths; find each tool fresh and stop if any check fails.

1. **KiCad:** `kicad-cli` and KiCad's bundled Python (Windows:
   `C:\Program Files\KiCad\<ver>\bin\`, highest `<ver>`). Confirm with
   `kicad-cli version`.
2. **pcbnew API:** with KiCad's Python run
   `import pcbnew; print(pcbnew.Version(), hasattr(pcbnew,'ExportSpecctraDSN'), hasattr(pcbnew,'ImportSpecctraSES'))`.
   Both must be `True`. (Verified on KiCad 10.0.3. If a future KiCad drops the
   SWIG API, stop and ask; don't improvise a replacement.)
3. **Java 21+:** `java -version`. If it's not on PATH, a bundled runtime is
   fine only if it is 21 or newer.
4. **freerouting.jar:** a `tools/` folder, the KiCad Freerouting plugin
   (`Documents/KiCad/<ver>/3rdparty/plugins/app_freerouting_kicad-plugin/jar/`),
   or ask the human.

If anything is missing or too old, **stop and ask the human to install it**,
naming exactly what's needed (e.g. "Install a Java 21+ JDK such as Eclipse
Temurin 21", "Install Freerouting 2.x", "Upgrade KiCad to 9+"). Don't work
around it.

## Routing (delegate to Freerouting)

    python tools/route_board.py <board>.kicad_pcb --from-scratch [--style hand|top] [--libs DIR]

This runs every step below on one board, in place (copy it first to compare).
Exit 0 = everything clean. `--libs DIR` points KiCad at stock `footprints/`,
`symbols/`, `3dmodels/` for machines without KiCad's libraries; otherwise
DRC/ERC flag every stock part as "library not found".

The steps, if you need to do them by hand:

0. Place ground-pad vias with `tools/gnd_via_place.py`. When re-routing from
   scratch, keep existing GND stitching vias and lock them.
1. Export DSN: `pcbnew.ExportSpecctraDSN(board, "board.dsn")`
2. Route headless: `java -jar freerouting.jar -de board.dsn -do board.ses -mp 20`
   (`-mp` = max passes; raise it for dense boards)
3. Import: `pcbnew.ImportSpecctraSES(board, "board.ses")`, then `board.Save(path)`.
4. Refill and DRC:
   `kicad-cli pcb drc --refill-zones --save-board --schematic-parity --exit-code-violations -o board-drc.rpt board.kicad_pcb`
5. Stitch: `python tools/gnd_via_place.py board.kicad_pcb --stitch`. If it
   placed vias, repeat step 4.
6. Checks: `tools/gnd_via_check.py`, `tools/pour_check.py`, `tools/style_check.py`.
7. Report DRC results, unrouted nets, ground-via failures, pour reach, lost
   pieces and dams, style check. Do NOT patch failures with hand-placed
   segments. Adjust rules, net classes, placement or Freerouting parameters and
   re-run, or flag the issue for a human to fix with KiCad's interactive
   (push-and-shove) router.

Close the board in the KiCad GUI before scripting against it. If a
`~<board>.kicad_pcb.lck` file is present, ask first.

### If Freerouting is unavailable
Stop and say so. Don't fall back to hand-routing or an ad-hoc routing script
unless explicitly told to.

### Always
- Keep `.dsn`, `.ses` and DRC reports out of version control.
- Summarize: nets routed/unrouted, DRC violation count, ground pads missing a
  via, pour reach and dams, the style check, and any rule changes made.
- Judge a result by DRC **and** style, not DRC alone. A clean board that runs
  everything on B.Cu is not done.
- Giving feedback works best spatially: the human circles an area, says what's
  wrong, and the agent turns that into router inputs (keepouts, layer costs,
  net classes, part moves, rip-up of the listed nets). It never turns into hand
  routes.
