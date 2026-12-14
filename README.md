# HPASSKit

Phone-only indoor positioning and navigation in Swift: magnetic-field maps, pedestrian dead
reckoning (PDR), floor-plan wall constraints and a particle filter, plus route planning.
Foundation only, no third-party dependencies (on Linux, system zlib for map packages).
iOS 16 / macOS 13 and later; Linux with Swift 6.1 and `zlib1g-dev`.

Chinese README: [README.zh-CN.md](README.zh-CN.md)

This repository is the algorithm core of the HPASS project. The iOS app, the backend, and all
maps, survey recordings and evaluation datasets are **not** part of it and are not licensed here.

The ideas we believe are new are described in [TECHNICAL_REPORT.md](TECHNICAL_REPORT.md).

## Modules

| Directory | What it does |
|---|---|
| `Sources/HPASSKit/Magnetic` | Magnetic maps (scalar and map-frame 3-axis vector fields), particle-filter localizer, cold start (sequence index, segmented matcher, forward check, alias guard), hard-iron calibration, survey map building and survey consistency grading |
| `Sources/HPASSKit/Fusion` | Attitude, step detection and length, heading, carry-mode classification, 2-D rigid alignment |
| `Sources/HPASSKit/Positioning` | Optional BLE fingerprint positioning, barometric floor detection |
| `Sources/HPASSKit/Routing` | Walkable graph, A\* with turn penalty, multi-stop ordering, navigation hints |
| `Sources/HPASSKit/Models` | Map and package formats, room-scan map building, IMDF export |
| `Sources/HPASSKit/Eval` | Replay and evaluation of recorded sessions |
| `Sources/hpass-replay`, `hpass-eval`, `hpass-build` | Command-line tools for replay, evaluation and map package building |

Units: lengths in centimetres in public APIs; screen coordinates (+x right, +y down);
`headingRad = 0` points along map +y.

## Build and test

```bash
swift build
swift test
```

The test suite uses synthetic maps and walks only.

## Localization

User-facing strings (quality hints, navigation instructions, report reasons) are English by
default and go through `L(key, english, args...)`. An app can supply its own translations with
`HPASSLocalization.load(json:)`, a flat JSON object from key to template with `{0}`, `{1}`
placeholders.

## Status

Research code under active development. APIs change without notice, and constants are tuned
on a small number of private test venues. Not production-hardened.

## Prior art

The building blocks are standard and implemented from the literature: particle filters with
PDR and magnetic maps, magnetic sequence matching, map-frame vector magnetic maps, wall-blocked
particles, hard-iron calibration, Weinberg step length, Mahony attitude, A\*. See the
"Prior art" section of [TECHNICAL_REPORT.md](TECHNICAL_REPORT.md).

## License

Apache License 2.0. Copyright 2026 Dawei Zhang. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
