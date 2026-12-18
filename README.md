# maze-shortest-path-blitz-dec18

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fsrx123/maze-shortest-path-blitz-dec18/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fsrx123/maze-shortest-path-blitz-dec18/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the make.fun bounty "Fastest Python 3.13 Maze Shortest-Path
Solver" by @fusu888. `main.py` (stdlib only) reads the only `.in` file
in `/input` (or `$MAKEFUN_INPUT_DIR`), solves every maze in it, and
writes one answer per line to `/output/<id>.out` (or
`$MAKEFUN_OUTPUT_DIR`), mode 0644.

## Algorithm

No single search wins on every maze shape, so the solver picks per
maze, after parsing the maze as flat bytes:

- The grid keeps its newline column as a wall sentinel and gains a
  wall row above and below, so neighbours of cell `x` are always
  `x-1, x+1, x-W, x+W` — no bounds or column checks, no wrap-around.
  A `bytes.translate` table turns walls/newlines into `1` and open
  cells into `0` at C speed.
- **Dense or small mazes** (≥42% walls, or <2500 cells — perfect
  mazes, narrow serpentines, dense no-path grids): bidirectional
  BFS expanding the smaller frontier one level at a time. First
  contact between the two regions gives the exact distance
  `da + db + 1`, because a contact cell deeper than the other
  frontier would already have claimed this side.
- **Sparse mazes** (open grids, pillar lattices, rooms, random
  walls): bucket A* with the Manhattan heuristic. A move toward E
  keeps `f = g + h` unchanged and a move away raises it by exactly
  2, so two stacks replace a heap entirely; a precomputed per-cell
  bitmask says which moves are "toward". On an open grid this
  expands roughly one cell per step of the path instead of the
  whole diamond BFS explores.
- Two guards keep A* out of its worst cases: a short probe BFS from
  E (≤2500 cells) returns -1 immediately if E is shut in a small
  region, and A* aborts to bidirectional BFS if the detour
  `f - Manhattan(S,E)` exceeds 48 after a few thousand expansions
  (wide serpentines, wall-with-one-gap), where BFS's cheaper
  per-cell cost wins.

Bitset BFS over Python integers was also benchmarked: competitive on
open grids but catastrophic on long corridors (its cost grows with
path length × grid size), so it is not used. A heap A* was likewise
measured and discarded — the bucket form above is several times
faster wherever A* helps at all.

## Benchmarks

Local Python 3.12, best of 3, per maze, vs a naive `deque` BFS with
a distance list (the reference approach):

| maze | naive BFS | this entry | speedup |
|---|---|---|---|
| open 550×550 | 199 ms | 1.7 ms | 119× |
| pillar lattice 550×550 | 157 ms | 1.8 ms | 86× |
| random 25% walls 550×550 | 177 ms | 8.5 ms | 21× |
| rooms with doors 550×550 | 192 ms | 11.7 ms | 16× |
| looped maze 551×551 | 151 ms | 25.7 ms | 5.9× |
| wall with one gap 550×550 | 205 ms | 75 ms | 2.7× |
| perfect maze 551×551 | 64 ms | 29.7 ms | 2.2× |
| wide serpentine 550×550 | 165 ms | 74 ms | 2.2× |
| serpentine 401×400 | 56 ms | 35.8 ms | 1.6× |
| **total** | **1365 ms** | **264 ms** | **5.2×** |

Correctness: all 3 public examples match exactly (the practice
test, 6 mixed mazes, runs in about 50 ms wall time including Python
startup locally); 670 generated mazes (1×N, N×1, 2×2, random walls
0–70%, sizes up to 250×250, batched multi-maze files) match a
reference BFS.
