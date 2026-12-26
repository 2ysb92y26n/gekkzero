# Protocol: GekkZero on UrbanNav-HK-Tunnel-1

Written before any sensor or ground-truth file of this dataset was opened. Changes made later are
listed under "Deviations", with the reason, and do not replace the original text.

## Question

How far is GekkZero from the truth when a real car loses GNSS in a real tunnel, does it admit how far
it may be off, and does it recover at the exit without calling the true signal false?

## Inputs

- Engine: commit `1a83c79`, unmodified, `EngineConfig::default()` except the fields that describe the
  hardware: `has_raw_baro = false`, `has_die_temp = false`, `capability_tier = PvtOnly`, because only
  position fixes are supplied. No mount is configured. Road matching stays off. No speed input.
- IMU, as recorded. **Primary: the Xiaomi 8 phone.** Secondary: the Xsens MTi-10.
- GNSS: the RINEX observations of a u-blox receiver of the car, solved with RTKLIB in single-point
  mode with broadcast ephemerides and Doppler velocity. No base station and no future data. Accuracies
  are those RTKLIB reports. If there are several receivers, the primary is the u-blox ZED-F9P and all
  others are reported too.
- Truth: NovAtel SPAN-CPT with post-processing. Used only for scoring, never as engine input.

## Definitions

- Horizontal error: distance between GekkZero's position and the truth at the truth's epochs.
- Tunnel: the longest interval between two consecutive accepted GNSS fixes supplied to the engine.
- Exit error: the error at the last truth epoch before the first fix after the tunnel.
- Baselines: the last fix held still, and the last fix moved on at its last GNSS velocity.

## Pass marks

| # | Claim | Passes if |
| --- | --- | --- |
| 1 | Honest error radius | true error <= `hpl_m` at 99 % or more of the epochs in the tunnel |
| 2 | Drift within the published budget | exit error <= the upper end of RFC-0001 section 8, column (a), interpolated log-log between outage lengths |
| 3 | Better than nothing | exit error below both baselines |
| 4 | Recovers | error <= 15 m from 15 s after the first fix after the tunnel, for 95 % of the epochs left |
| 5 | No false alarm | never `SuspectSpoof` or `ConfirmedSpoof`; nobody was spoofing |

Every mark is reported for every run. A failed mark is reported as failed.

## What this cannot show

One drive is not a statistic. It says nothing about the UAE, about jamming or spoofing, about other
phones, or about the GekkGo app.

## Deviations

None so far.
