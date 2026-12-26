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

Made after opening the files and before the first run of the engine on them.

1. **Fixes come from the receivers, not from RTKLIB.** The dataset has no ephemeris files, but it has
   the NMEA output of each receiver, recorded live. That is what an app gets. The pass marks and the
   primary run (Xiaomi 8 IMU with the u-blox F9P) stay. Every receiver is run with both IMUs.
2. **Which fixes count.** Lines with a valid checksum, RMC status `A` where there is an RMC, and GGA
   quality 1, 2, 4 or 5. Quality 6 is the receiver's own estimate, not a fix.
3. **Accuracies.** Horizontal and vertical 1-sigma from GST where the receiver sends it, else 5 m x
   HDOP and 1.5 times that. No receiver states a speed accuracy, so it is passed as missing. A second
   set of runs assumes 0.5 m/s, a typical value of the Android API, to show how much that matters.
   NMEA has no vertical speed; it is passed as 0.
4. **Clock of the phone.** Its IMU stamps are 6.396 s ahead of the GPS-disciplined recorder. The median
   difference is subtracted. Turn rates of phone and truth then correlate at 0.999 without a lag.
5. **The truth is not good to 5 cm in the tunnel.** Its quality flag is 6 there: inertial only, smoothed
   from both ends. The dataset gives no accuracy for that part. Errors of a few metres mean nothing.

Made after the first run, without changing any other result:

6. The Huawei receiver leaves the geoid height out, which stopped the converter. The value of the other
   receivers (-1.6 m) is used instead.
