# Roadmap

This is a statement of direction, not a promise. Time windows are tentative: GekkZero has one maintainer and work moves with available time and data. Open issues and [milestones](https://github.com/GekkGo/gekkzero/milestones) are the current state.

Last reviewed: 2026-12-28.

## Now: trust the recovery behaviour (tentatively the first half of 2027)

- Fewer false spoofing alarms when GNSS returns after an outage ([#20](https://github.com/GekkGo/gekkzero/issues/20)).
- Tell receiver speed errors apart from spoofing, and recover from a bad speed reading ([#21](https://github.com/GekkGo/gekkzero/issues/21), [#22](https://github.com/GekkGo/gekkzero/issues/22)).
- Profile and reduce the cost of processing an IMU sample ([#25](https://github.com/GekkGo/gekkzero/issues/25)).
- Better tests, documentation and accessibility of the demo, through the [starter issues](https://github.com/GekkGo/gekkzero/issues?q=is%3Aissue+is%3Aopen+label%3A%22good+first+issue%22).

## Next: evidence from real receivers (tentatively through 2027)

- Positioning regressions on u-blox M8T receivers ([#23](https://github.com/GekkGo/gekkzero/issues/23)).
- Detection of gradual drift without more false alarms ([#24](https://github.com/GekkGo/gekkzero/issues/24)).
- Recordings of moving receivers under interference, TEXBAT replays and more drives with reference positions ([#26](https://github.com/GekkGo/gekkzero/issues/26), [#7](https://github.com/GekkGo/gekkzero/issues/7)).

## Later: maps and bindings (tentatively the second half of 2027 or after)

- Road map matching in the C ABI and WebAssembly ([#8](https://github.com/GekkGo/gekkzero/issues/8)).
- A compiler from OpenStreetMap or Overture data to `.ggtile` archives ([#10](https://github.com/GekkGo/gekkzero/issues/10)).
- Swift and Kotlin packages, ROS 2 and MAVLink adapters, and an optional off-real-time smoother, as described in [RFC-0001](RFC-0001.md). No date is set for these.

## What we do not plan to do in 2027

- Certify GekkZero for safety-of-life or other safety-critical use.
- Claim that spoofing is always detected. A single-antenna phone cannot promise that.
- Process raw radio samples (I/Q) on the device, or design antennas or RF hardware.
- Build a map display, routing or a user interface. GekkZero sits underneath them.
- Run a hosted location service or collect telemetry from users.
- Add copyleft dependencies or put ODbL-derived geometry into the engine or binding crates.
- Promise a stable API before `1.0`. The [changelog](../CHANGELOG.md) lists what breaks.

## Known limitations

See [Status and limits](../README.md#status-and-limits), the [recorded drives](../bench/urbannav/README.md) and the [spoofing report](../bench/spoofing/README.md).

## Proposing a change to the roadmap

Open a [feature or RFC proposal](https://github.com/GekkGo/gekkzero/issues/new?template=feature_request.yml) or a [discussion](https://github.com/GekkGo/gekkzero/discussions). Say what problem it solves, how it would be checked and whether you want to work on it. The maintainers review this file at each minor release and at least every six months.
