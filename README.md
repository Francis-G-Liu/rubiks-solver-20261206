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
  read off that geometry, so no move table is copied from anywhere.
- Two-phase (Kociemba-style) search written from scratch: phase 1 drives
  twist, flip and UD-slice coordinates into the subgroup
  G1 = <U, D, R2, L2, F2, B2>; phase 2 finishes inside G1 with
  corner-perm, UD-edge-perm and slice-perm coordinates. All move tables
  and pruning tables are generated at startup: BFS tables over coordinate
  pairs (slice x twist, slice x flip, twist x flip, corner x slice,
  edge x slice, a corner/edge subset table for phase 2), pattern
  databases over cubie subsets (6 corners and 5 edges, with orientation),
  and a BFS ball of radius 8 around the solved state in G1 that gives
  exact phase-2 distances near the goal.
- Shortening: an opening pass at the smallest phase-1 depths gives an
  initial total, then target-bounded rounds look for strictly shorter
  totals. Phase-1 children are ordered by their total-length lower bound
  and leaves by their phase-2 lower bound, so promising finishes come
  first; phase-2 finishes share a transposition table and a result cache
  across the whole run. The search also runs on the inverse cube and on
  the cube conjugated by rotations moving the UD axis to the RL and FB
  axes. Work is allocated in two passes over the set: every cube is
  solved first, then the remaining node budget goes to the cubes with
  the longest solutions, in chunks that double while a cube fails to
  improve. A window polish re-solves short windows of the best solution
  (a shorter sequence with the same cubie effect replaces the window),
  and a final pass replaces short windows by shorter sequences found by
  a meet-in-the-middle effect lookup.
- Determinism: work is budgeted by search-node counts, never by the
  clock, so two runs write identical bytes.

## Run locally

```
mkdir -p out
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=out node main.ts
```

---

Entered by [Francis-G-Liu](https://github.com/Francis-G-Liu) · make.fun ref=weyfgvzj
