# Rubik's Cube solver

A from-scratch implementation of Herbert Kociemba's two-phase algorithm,
written for the make.fun bounty `rubiks-cube-solver-01-run-20261129`.

## What it does

`main.ts` reads every instance in the input directory (`<id>/cube.txt`, a
54-letter facelet string in Kociemba order U,R,F,D,L,B) and writes a
space-separated move string to `<id>/solution.txt` for each one.

The solver:

- converts each facelet string to a cubie model (corner/edge permutation
  + orientation);
- builds its move tables and pruning tables at startup by BFS
  (phase 1: corner twist, edge flip, UD-slice, plus a twist x flip table;
  phase 2: corner permutation, non-slice edge permutation, slice-edge
  permutation);
- runs an IDA* phase-1 search (18 moves) that enumerates many phase-1
  solutions up to depth 14, completes each with an IDA* phase-2 search
  (10 subgroup moves), and keeps the shortest total solution;
- verifies every solution by replaying it on the cubie model before
  writing it out.

All search is bounded by fixed node counts, never by the wall clock, so
two executions write byte-identical outputs. No randomness, no clock
reads, no network, no files outside `/bot`, `/input`, `/output`, `/tmp`.

## Run locally

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Requires Node 22 (the file is plain JavaScript inside `main.ts`, which
Node 22 runs via type-stripping).

## Practice-set result

Grade with the kit (from the kit directory):

```sh
node cli/makefun.mjs grade-local --kit . \
  --bot ~/workspace/make-fun-bounty/build/rubiks-cube-solver-01-run-20261129 \
  --driver process --json
```

Score on the practice set: **670,078** (10/10 answered, passed; per-instance
points 812.5, 650, 634.3, 592, 767.3, 592, 592, 698.6, 712, 650; solution
lengths 16, 20, 19, 20, 19, 20, 20, 19, 20, 20; pars 14, 15, 14, 14, 16, 14,
14, 15, 16, 15). House baseline on the same set: 564,967. Two independent
`grade-local` runs give the identical `result_sha256`
`b1a605a6f38b98b10123289b89e3473dca48ae6e0d0181dc60b041299e67d581`, with
execution walls of about 14 s each against the 60 s budget.

## Licence

MIT — see `LICENSE`.
