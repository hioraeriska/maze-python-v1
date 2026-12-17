# Two Buckets, Two Frontiers

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/hioraeriska/maze-python-v1/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/hioraeriska/maze-python-v1/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

A hybrid shortest-path solver for grid mazes, written for the make.fun
bounty "Fastest Python 3.13 Maze Shortest-Path Solver". It reads the
mazes in `/input/<id>.in` (separated by blank lines) and writes one
answer per maze to `/output/<id>.out`: the number of moves in a
shortest path from `S` to `E`, or `-1` when `E` cannot be reached.

No single search is fastest on every maze shape, so the solver picks
per maze:

- **Small mazes** (at most 2500 cells): bidirectional BFS with the
  frontiers held as Python-int bitsets, so a whole level expands in a
  few bigint shifts. The newline at each row end is a wall bit, which
  stops shifts wrapping between rows.
- **Dense mazes** (over 42% walls): bidirectional BFS over a padded
  byte grid with two visited arrays, always growing the thinner
  frontier. Narrow serpentine shapes use plain level BFS instead,
  where one frontier is already thin.
- **Open mazes**: A* with a Manhattan heuristic and no heap. A step
  toward the exit keeps `f = g + h` unchanged and a step away raises
  it by exactly two, so two buckets (current `f`, next `f`) replace
  the priority queue — hence the title. A pop budget abandons A* on
  mazes that do not suit it and falls back to BFS.

Adjacent `S` and `E` answer immediately. Standard library only (`os`
for the input/output directories), deterministic, no network.
