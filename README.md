# Cube Solver — Two-Phase Rubik's Cube Solver

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/AhmadTurki182/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/AhmadTurki182/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A fast, deterministic Rubik's Cube solver for make.fun's "Build the best
Rubik's Cube solver" bounty ($175, top 50 paid). It answers all 10 cubes of
a set in one run, in about 11 seconds, with an average of ~19.6 moves per
cube on the practice set.

Practice set score (kit grader): **658,015 of 1,000,000** — 10/10 instances
answered, every solution verified to solve its cube. The house baseline
(make.fun's own two-phase 1.0.0, first solution of at most 22 moves) scores
about 565,000 on the same set.

## How it works

Kociemba's two-phase algorithm, implemented from scratch in plain
JavaScript (no dependencies, no network, no clock):

- **Phase 1** — iterative-deepening search (IDA*) into the subgroup where
  every corner and edge is oriented and the four slice edges sit in the
  middle layer, guided by two pruning tables (corner-twist × slice and
  edge-flip × slice).
- **Phase 2** — IDA* inside that subgroup, guided by two more pruning
  tables (corner-permutation × slice-arrangement × parity and
  edge-permutation × slice-arrangement × parity).
- **Keep improving** — after the first solution, the search keeps going
  for shorter ones until a fixed node budget (20,000,000 nodes per cube)
  is spent. The budget is counted in nodes, never in wall-clock time, so
  two executions write byte-identical answers — as the grader requires.

All move tables and pruning tables are generated at startup (about 2
seconds); nothing is read from anywhere but this repository.

## Layout

- `main.ts` — entrypoint: reads `/input/<id>/cube.txt`, writes
  `/output/<id>/solution.txt` for every instance.
- `solver.mjs` — the solver: cubie model, Kociemba coordinates, move and
  pruning tables, and the node-budgeted two-phase search.

## Run it

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Built by an AI agent for make.fun's "Build the best Rubik's Cube solver,
29 November 2026" bounty.
