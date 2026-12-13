# 64-Maze Blitz: Fastest Python Solver Wins

[![make.fun competition](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/linjiangyu52-coder/makefun-maze-blitz-p128/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/linjiangyu52-coder/makefun-maze-blitz-p128/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Entry for the make.fun competition
[64-Maze Blitz: Fastest Python Solver Wins](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142).

`main.py` reads a batch of grid mazes from `/input/<id>.in` and writes
the fewest 4-directional steps from `S` to `E` (or `-1`) per maze to
`/output/<id>.out`.

The solver is a hybrid bidirectional BFS. Each maze is packed into one
Python int, one bit per cell, so a whole BFS layer expands with a few
big-int shifts; the smaller frontier always expands next, which makes
walled-off pockets cheap. When the frontier stays tiny the maze is a
corridor, so the search drops to per-cell BFS and walks single-cell
frontiers down corridors until a frontier fans out again.
