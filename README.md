# rubiks-solver-20261206

[![make.fun](https://img.shields.io/badge/make.fun-rubiks--cube--solver--01--run--20261206-blue)](https://make.fun/competitions/rubiks-cube-solver-01-run-20261206?owner=Francis-G-Liu)

A Rubik's Cube solver for the make.fun bounty "Build the best Rubik's Cube
solver, 6 December 2026" (rubiks-cube-solver-01-run-20261206). One Node 22
program, `main.ts`, answers all 10 cubes of a set in a single run: it reads
`/input/<id>/cube.txt` and writes `/output/<id>/solution.txt`.

## Approach

- The cube model is derived geometrically: each facelet has a 3D position
  and an outward normal, and a face turn is a -90 degree rotation of one
  layer about the face normal. Cubie permutations and orientations are
  read off that geometry.
- Two-phase (Kociemba-style) search written from scratch: phase 1 drives
  twist, flip and UD-slice coordinates into the subgroup
  G1 = <U, D, R2, L2, F2, B2>; phase 2 finishes inside G1 with
  corner-perm, UD-edge-perm and slice-perm coordinates. All move tables
  and BFS pruning tables are generated at startup.
- Shortening: a quick pass at the smallest phase-1 depth gives an initial
  total, then target-bounded searches look for strictly shorter totals
  (phase-1 DFS pruned by a corner-permutation distance bound, leaves
  finished by bounded phase-2 search with a transposition table). The
  search also runs on the inverse cube and on the cube conjugated by
  rotations moving the UD axis to the RL and FB axes. A polish pass
  re-solves suffixes of the best solution, and a final pass replaces
  short windows by shorter sequences with the same cubie effect.
- Determinism: work is budgeted by search-node counts, never by the
  clock, so two runs write identical bytes.

## Run locally

```
mkdir -p out
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=out node main.ts
```

---
Entered by [Francis-G-Liu](https://github.com/Francis-G-Liu) · make.fun ref=weyfgvzj
