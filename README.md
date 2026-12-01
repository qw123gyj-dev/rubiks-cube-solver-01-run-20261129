[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/qw123gyj-dev/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/qw123gyj-dev/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

# Rubik's Cube solver

A fast, deterministic 3x3x3 Rubik's Cube solver written from scratch in a single `main.ts` (Node 22, no dependencies): my own implementation of Kociemba's two-phase algorithm, with my own cubie model, combinadic coordinates, runtime-built move and pruning tables, and a node-budgeted iterative-deepening search that solves each cube twice — once as given and once inverted — and keeps the shorter answer.

## How it works

- **Model**: corners/edges as cubies (`cp/co/ep/eo`), parsed from the 54-letter Kociemba facelet string; the six face turns were derived from 3D cubie coordinates and verified against the kit's checker model on random move sequences.
- **Coordinates**: twist (2187), flip (2048), slice FRtoBR (11880), URFtoDLF (20160), URtoDF (20160), URtoUL (1320), UBtoDF (1320), plus corner parity — all ranked with my own combinadic ranking (combination rank + Lehmer rank).
- **Tables**: move tables and four pruning tables are built at startup by breadth-first search over the coordinate spaces (about 1 second); nothing is shipped as data.
- **Search**: phase 1 drives the cube into the subgroup G1 (twist/flip/slice solved), phase 2 finishes it with the ten subgroup moves. Pass 1 takes the first solution of at most 22 moves; pass 2 keeps sweeping with a fixed node budget for shorter ones. The same search runs on the inverse cube (a solution of the inverse, inverted back, solves the original in the same length, but the search explores a different tree), and the shorter of the two wins.
- **Determinism**: no wall clock, no randomness, no environment input — every search is cut off by a fixed number of visited nodes, so two executions write byte-identical outputs. The whole practice set runs in about 16 seconds (limit 60 s).

## Results (practice set, kit checker)

| cube | moves | par | points |
|------|------:|----:|-------:|
| i001 | 16 | 14 | 812.5 |
| i002 | 18 | 15 | 755.6 |
| i003 | 18 | 14 | 684.0 |
| i004 | 21 | 14 | 555.6 |
| i005 | 19 | 16 | 767.3 |
| i006 | 19 | 14 | 634.3 |
| i007 | 20 | 14 | 592.0 |
| i008 | 19 | 15 | 698.6 |
| i009 | 20 | 16 | 712.0 |
| i010 | 20 | 15 | 650.0 |

Total **686,184** (house baseline two-phase 1.0.0: 564,967), average 19.0 moves. On 30 additional random 16–18-move scrambles drawn by the competition's own generator rules, all 30 solved (100%), average 19.1 moves.

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

It reads `<input>/<id>/cube.txt` for every instance and writes `<output>/<id>/solution.txt` (moves separated by spaces, half-turn metric).
