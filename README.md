# maze-speed-20261219

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/omelet25/maze-speed-20261219/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/omelet25/maze-speed-20261219/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

A fast Python 3.13 maze shortest-path solver for the
[make.fun bounty](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447).
It reads the mazes in `$MAKEFUN_INPUT_DIR/<id>.in` (falling back to
`/input`) and writes one shortest-path length per maze, or `-1` when
the exit is unreachable, to `$MAKEFUN_OUTPUT_DIR/<id>.out`
(falling back to `/output`).

## How it works

An adaptive hybrid, standard library only:

- A wall-free maze is answered by its Manhattan distance; a one-row or
  one-column maze by a direct scan between `S` and `E`.
- Small mazes go straight to a cell-by-cell bidirectional BFS that
  always expands the smaller frontier.
- Larger mazes start with a bit-parallel BFS: the grid is one Python
  integer (one bit per cell, each row's newline is a wall bit so shifts
  cannot wrap between rows) and every BFS level is a few
  C-implemented big-integer shifts and masks.
- When the frontier stays narrow (long corridors, perfect mazes),
  where big-integer levels stop paying off, the search hands its exact
  state — visited set, frontier and depth — to the cell BFS instead of
  starting over, so no explored work is wasted and the cases that make
  pure bit-parallel search time out stay fast.

## Run it

```sh
MAKEFUN_INPUT_DIR=/input MAKEFUN_OUTPUT_DIR=/output python3 -P -s main.py
```

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
