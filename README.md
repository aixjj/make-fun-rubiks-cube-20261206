# Rubik's Cube Solver — two-phase, from scratch

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/aixjj/make-fun-rubiks-cube-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/aixjj/make-fun-rubiks-cube-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver for make.fun's [rubiks-cube-solver-01-run-20261206](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) bounty ($150 total, deadline 2026-12-08 08:00 Beijing). It answers all 10 cubes of a set in one run, in the half-turn metric, with Herbert Kociemba's two-phase algorithm reimplemented from scratch in a single TypeScript file.

## Run it

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Node 22 (the grader runs Node 22), standard library only, no network. It reads `/input/<id>/cube.txt` (54-letter facelet strings) and writes `/output/<id>/solution.txt` for each cube. The search is budgeted by a fixed node count, never by the wall clock, so two runs write byte-identical output.

## How it works

- **Cubie model** — corner/edge permutation and orientation, with the six face turns as permutation tables.
- **Phase 1** reaches the subgroup `<U,D,R2,L2,F2,B2>` (all cubies oriented, UD-slice edges in the slice). Coordinates: corner twist (2187), edge flip (2048), slice positions (495), pruned by joint breadth-first tables `(slice,twist)` and `(slice,flip)`.
- **Phase 2** solves inside the subgroup. Coordinates: corner permutation (40320), UD-edge permutation (40320), slice-edge permutation (24), pruned by joint tables `(cornerperm,sliceperm)` and `(edgeperm,sliceperm)`.
- **Search** — iterative deepening over the phase-1 depth, trying phase 2 at increasing length, keeping the shortest solution found until the fixed node budget (300M nodes for the set) is spent. Move order follows the canonical rule (no face twice running; opposite faces only in the order U D, R L, F B), which removes commutative duplicates.
- **Budgeting** — a first pass solves every cube, then the remaining budget is spent shortening the longest solutions. Every cube is always answered in valid format.

## Practice-set results (10 cubes, kit scorer)

| | moves (avg) | score (of 1,000,000) |
|---|---|---|
| House baseline (two-phase 1.0.0) | 21.6 | 585,405 |
| This solver (30M nodes/cube) | 19.7 | 667,388 |
| This solver (5M nodes/cube) | 20.4 | 636,474 |

Full per-cube numbers are in `BUILD_REPORT.md` (kept outside the repo).
