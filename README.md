# Maze Py313 Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/duyplus2022/maze-py313-solver/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/duyplus2022/maze-py313-solver/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the make.fun bounty "Fastest Python 3.13 Maze Shortest-Path
Solver": for every maze in a test file, print the number of moves in a
shortest 4-directional path from `S` to `E`, or `-1` when `E` cannot
be reached. Entries that pass every hidden test are ranked by least
total CPU time.

## Approach

Exact bidirectional breadth-first search in three gears:

1. **Monotone shortcuts** — adjacent endpoints, a clear straight or
   L-shaped Manhattan-optimal route, and endpoints walled in on all
   four sides are settled in O(1) or O(R+C) before any search.
2. **Chessboard half-bitset BFS** — with an odd row stride, cells
   split by index parity into two Python ints; one expansion step is
   a few big-int shifts and ANDs over half the grid. Both sides
   advance in lockstep, four pairs at a time, with an exact rewind
   on contact so the reported distance is precise.
3. **Corridor sprint** — when both frontiers stay narrow (perfect
   mazes, serpentines), the solver switches to a flat bytearray BFS
   whose lone frontier cell sprints down straight one-cell-wide
   corridors instead of paying a loop turn per cell.

The program reads `/input/<id>.in` (or `MAKEFUN_INPUT_DIR`) and
writes one answer per maze to `/output/<id>.out`. Pure Python 3.13
standard library; only `os` is imported.

## How it runs

The grader runs `python3 -P -s main.py` once per test case. The
single `.in` file in the input directory holds one or more mazes
separated by exactly one empty line; the program writes one integer
per maze, in order, to the matching `.out` file. Output is
deterministic: two runs over the same input write identical bytes.

## Verification

- All 3 public examples pass (brief examples, 16 edge mazes, the
  practice test).
- 181 fuzz mazes (random walls up to 65%, perfect mazes with loops,
  serpentines, degenerate 1×N / N×1 grids) match an independent
  deque-BFS oracle exactly.
- Stress set (a ~313k-cell perfect maze, a 401×800 serpentine,
  near-percolation random walls) solves in well under the 1.9 s
  per-test cap.
