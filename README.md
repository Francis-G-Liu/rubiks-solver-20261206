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
  corner-perm, UD-edge-perm and slice-perm coordinates. Phase-1
  solutions are enumerated depth by depth, each finished by an optimal
  bounded phase-2 search, and the search also runs on the inverse cube
  and on the cube conjugated by rotations moving the UD axis to the RL
  and FB axes (six frames in all). All move tables and BFS pruning tables
  are generated at startup.
- Phase 2 is accelerated by a meet-in-the-middle table: every G1 state
  within 8 moves of solved is stored in a hash table with its distance
  and parent move, so the bounded phase-2 DFS can splice in an exact
  finish instead of searching to the bottom.
- Phase-1 pruning uses an exact corner pattern database: distances in
  the corner space (corner permutation x twist, 88M states) reduced by
  the 48 cube symmetries to 984 permutation classes, computed by BFS
  over symmetry classes and embedded nibble-packed and deflated. At
  startup the symmetry tables used to canonicalize a corner state are
  rebuilt from geometry, and the database is expanded into a direct
  (corner permutation x twist) lookup table so the search inner loop
  pays one table read per child. A transposition table over phase-1
  states
  (coordinates plus the full edge permutation) prunes repeated subtrees,
  and children are ordered by their phase-1 bound and phase-2 corner
  distance so improving leaves appear early.
- A hybrid DFS over all 18 moves, pruned by max(phase-1 distance, corner
  distance) against the incumbent, finishes exactly whenever it reaches
  G1. Suffixes of the incumbent solution are re-solved with the
  two-phase search, and windows of the incumbent are replaced by shorter
  sequences with the same cubie effect.
- Determinism: work is budgeted by search-node counts, never by the
  clock, so two runs write identical bytes. A quick first pass solves
  every cube; the remaining node budget is allocated in rounds weighted
  by each cube's difficulty (incumbent length minus its lower bound),
  deepening phase-1 depth 12 to 14 with statistics-guided hunts, and a
  final stage spends the leftover budget on phase-1-depth-15 hunts for
  cubes still at 18 moves or more (depth-14 completion provably cannot
  beat the incumbents on stuck cubes, so the next move needs depth 15).

## Run locally

```
mkdir -p out
node main.ts <input-dir> out
```

---

Entered by [Francis-G-Liu](https://github.com/Francis-G-Liu) · make.fun ref=weyfgvzj
