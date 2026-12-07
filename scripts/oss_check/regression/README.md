# Regression of the Swift port: 16 end-to-end runs

`regression.sh <OrbSlamSwift folder> <out folder> [quick]` builds `scripts/oss_run` from the given
port folder, runs it on our 8 recordings in `code/runs` (advio-15, iphone-lego1..3, iphone-pots1..2,
9559250e9a, 76f5cdbb01), mono-inertial and mono, and compares the written trajectories `f_x.txt` and
`kf_x.txt` byte for byte with `baseline/`. Expected last line: `REGRESSION: IDENTICAL (16 runs)`.
`quick` runs only the 4 short cases (76f5cdbb01 and iphone-pots1).

The port is deterministic, so a change that is meant to keep the results (a refactoring, a comment, a
guard that acts only where upstream crashes) must leave all 16 runs identical. A change that is meant
to change results needs a new baseline and a note in `StrayScanner/OrbSlamSwift/README.md`.

## The baseline

`baseline/<recording>_<mi|mono>/` holds `f_x.txt` and `kf_x.txt` of the plain port as of 5 Dec 2026
(the start state of the plain port, with the optimizer's Schur products already in Eigen's order).
9559250e9a mono-inertial has no files: the run resets its last map shortly before the end, so it
writes no trajectory (the C++ does the same).

Runs against this baseline:

- 5-6 Dec 2026, the final gate of the plain port: `REGRESSION: IDENTICAL (16 runs)`.
- 6 Dec 2026, after the last two guards (`OptimizerInertial.swift` `tcwOf`, the zero rotation in
  `Sim3Solver.swift`): `REGRESSION: IDENTICAL (16 runs)`.
- Not rerun since: the clean-up of 7 Dec 2026 changed only comments and documents in the port itself
  (it also changed some unit checks, see StrayScanner/OrbSlamSwift/README.md, "When the checks last
  ran"), and moved this script and its baseline into the repository (the script is a rewrite of the one used
  in those runs, with the same cases and comparison).

Needs the vocabulary (`scripts/make_vocabulary/build.sh`) and the recordings in `code/runs`
(not in git).
