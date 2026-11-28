# KiCad + AI routing kit

Rules and tools for getting an AI coding agent (Claude Code, Codex, Cursor, etc.)
to route KiCad PCBs **well**, without letting it invent copper itself.

The short version of what we learned: an LLM should never write track or via
coordinates. It is good at *driving* a real router (Freerouting), setting up
rules and net classes, and measuring the result. These tools let it do that and
check its work: DRC, a via at every ground pad, ground pour that reaches
everywhere, and a routing style that looks hand-routed.

## If you are an AI agent reading this

1. Read [`ROUTING_RULES.md`](ROUTING_RULES.md). It is written to be pasted into
   the project's `CLAUDE.md` / `AGENTS.md`. Follow it as policy.
2. Put the five `.py` files in a `tools/` folder at the repo root (they import
   each other, so keep them together).
3. Do the preflight in `ROUTING_RULES.md` before routing anything. If a tool is
   missing, ask the human to install it. Don't work around it.
4. Run every script with **KiCad's bundled Python** (it has `pcbnew`), not the
   system Python.

## Files

| File | What it does |
|---|---|
| `ROUTING_RULES.md` | The policy: no hand routing, ground vias, pour reach, routing style, Freerouting gotchas. Drop into `CLAUDE.md`. |
| `route_board.py` | The whole pipeline on one board: preflight, set ground-zone rules, place ground vias, export DSN, run several Freerouting variants in parallel, import the best, refill, stitch, repair the pour, final DRC/ERC/checks, summary. Exit 0 = clean. |
| `gnd_via_place.py` | Places a locked 0.6/0.3 mm via on the thermal spoke of every SMD ground pad, clearance-checked. `--stitch` (after routing) joins cut-off pour and islands with one via each. |
| `gnd_via_check.py` | Checks that every SMD ground pad has a via. Exit 1 lists failures. |
| `pour_check.py` | Ground pour *reach* per layer, lost pieces (islands KiCad silently deletes), and *dams*: gaps narrow enough to pass DRC that still block the pour. `--svg map.svg` draws it. |
| `style_check.py` | Scores a routed board against hand-routed style targets (F.Cu share, bundling, 45° bends, B.Cu run length, vias per net). |

## Requirements

- **KiCad 9+** (built and tested on **KiCad 10.0.3, Windows**). Its Python must
  have `pcbnew.ExportSpecctraDSN` and `pcbnew.ImportSpecctraSES`.
- **Java 21+** (for Freerouting 2.x).
- **Freerouting 2.x** jar. `route_board.py` looks in `tools/freerouting*.jar`,
  the KiCad Freerouting plugin folder, and `%LOCALAPPDATA%/freerouting/`, or
  takes `--freerouting PATH`.

`route_board.py` expects `kicad-cli` in the same folder as the Python running
it. That's how KiCad installs on Windows. On macOS/Linux you may need to adjust
the `BIN`/`CLI` lines near the top.

## Typical use

```sh
# Windows example; use your KiCad version's path
PY="C:/Program Files/KiCad/10.0/bin/python.exe"

# full route, in place (copy the board first if you want to compare)
"$PY" tools/route_board.py myboard/myboard.kicad_pcb --from-scratch

# F.Cu-first style: B.Cu used only for short hops
"$PY" tools/route_board.py myboard/myboard.kicad_pcb --from-scratch --style top

# individual checks
"$PY" tools/gnd_via_check.py myboard.kicad_pcb
"$PY" tools/pour_check.py    myboard.kicad_pcb --svg pour.svg
"$PY" tools/style_check.py   myboard.kicad_pcb
```

Close the board in KiCad before running anything against it.

Add these to `.gitignore`:

```
*.dsn
*.ses
*-drc.rpt
*-drc.json
*-erc.json
*-erc.rpt
*-pour.json
*-pour.svg
*-locked.txt
freerouting*.log
```

## Things to tune for your own boards

- **Style targets** (`style_check.py`, `TARGETS` at the top) and the style
  table in `ROUTING_RULES.md` come from measuring *my* 45 hand-routed two-layer
  boards. If you route differently, measure a few of your own boards with
  `style_check.py` and change the numbers.
- **Track widths** for the hand style: `HAND_WIDTHS` in `route_board.py`
  (0.2 mm signal, 0.5 mm power). Power nets are found by name with the
  `POWER_NET` regex.
- **Ground nets**: any net whose name contains `GND` (`--net-pattern` changes it).
- **Routing variants**: `VARIANTS` in `route_board.py`, i.e. layer costs, via
  cost, fan-out on/off.
- `route_board.py` ends by rebuilding a board catalog site (`whats_here/`) that
  isn't part of this kit. It skips itself when that script isn't there, or you
  can pass `--no-catalog`.

## Known limits

- Two-layer boards are what this was built and measured on.
- Freerouting doesn't pack tracks into tight bundles by itself. On dense boards
  the best results came from staged routing (bus first, F.Cu only, then the
  rest, with keepouts). That's described in the rules but not automated yet.
- Freerouting is not deterministic, so two runs on one board can differ.
  `route_board.py` runs several variants and keeps the best for that reason.
