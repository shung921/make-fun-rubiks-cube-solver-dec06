# Rubik's Cube Solver — make.fun, 6 December 2026

[![bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/shung921/make-fun-rubiks-cube-solver-dec06/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/shung921/make-fun-rubiks-cube-solver-dec06/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

Prepared for “Build the best Rubik's Cube solver, 6 December 2026”
(`rubiks-cube-solver-01-run-20261206`, $150 prize pool), scheduled from
2026-12-06 08:00 through 2026-12-08 08:00 Beijing time.

## Method

- Kociemba two-phase iterative-deepening search with cubie coordinates and four
  BFS pruning tables, built at startup using fast permutation ranking.
- Three forward and three inverse frames share the main search budget. The
  final 25% is reserved for goal-side single-turn suffixes; no premoves are used.
- Phase 2 memoizes proven-impossible depth bounds. Phase 1 has a depth cap of 12.
- The solver budgets 75 million search nodes across the group by default and
  never consults a clock or randomness.

## Run

The grader runs `node /bot/main.ts` with Node 22. The entry point is plain
JavaScript with no external dependencies. It reads `/input/<id>/cube.txt` (54
facelets in U/R/F/D/L/B order) and writes `/output/<id>/solution.txt` (moves in
the half-turn metric). The group has 10 cubes and a 60-second wall-clock limit.

```sh
MAKEFUN_INPUT_DIR=path/to/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

For local benchmarks, `MAKEFUN_TOTAL_BUDGET` optionally overrides the group
node budget.

## Practice Verification

Verification uses the November 29 practice inputs and the local kit checker;
this is a proxy, not a December 6 hidden-set result.

On Node 24.22.1, the 75M-node run scored **750,024 / 1,000,000** in **36.289 s**
and solved **10/10** cubes. Move counts for `i001`–`i010` were
`16/17/18/19/17/16/20/19/20/17`. A second run took **35.447 s** and produced
byte-identical output. The Node 22 compatibility check was static only.

## Files

- `main.ts` — solver entry point, including table generation.
- `README.md` — method and local validation.
- `LICENSE` — MIT license.
- `.makefun/owner.json` — entry ownership metadata.
