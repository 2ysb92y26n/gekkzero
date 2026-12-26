# Retest protocol: after fixing the false alarms and the missing heading

Written after the first test ([README.md](README.md)) and before any change to the engine. Later changes
to this text are listed under "Deviations" and do not replace it.

## Question

Two things went wrong on the tunnel drive: the engine called true signals false, and it entered the
tunnel without knowing where the phone points. Are both fixed, and on drives the fixes were not made
with?

## Drives

| Drive | Use |
| --- | --- |
| `UrbanNav-HK-Tunnel-1` | Development. Its results show what the fixes do, not how well they generalise. |
| `UrbanNav-HK-Medium-Urban-1` | Development. |
| `UrbanNav-HK-Deep-Urban-1` | Held out |
| `UrbanNav-HK-Harsh-Urban-1` | Held out |

No sensor, receiver or truth file of a held-out drive is opened before the engine is frozen in a commit.
They are then run once with that commit. If the engine is changed after that, the drive counts as a
development drive from then on, and the results of the frozen engine stay in the report. The files, by
SHA-256:

```text
2ce5ffdc984c6a814faa2c2be6c470289e869457d89f9d7a67eeedef3b171efd  deep/gnss.zip
cb35bc9ebfb171147d290672a46b9d7426475501c922d84ae81edde92c3ba272  deep/gt/gt.txt
3c0efe07dc2b0b1ea5fd269d32ddeb75624dbfe6808bb2f237b973676b669102  deep/phone/phone_imu.csv
40ade891c52bdc0a262a92eae6d4b1376a5cee7d0b485fb729a51248737228f0  deep/xsens/xsens_imu.csv
e5d5ae3a16d47cf3c94f25d7694e91903bbd06f6855959ab0f60c97273ed18e4  harsh/gnss.zip
a05edc4641623a3ddf5d04fe9f36262bf7ae76ce9c87953d5c7840790324a317  harsh/gt/gt.txt
edb198e1a50d380f21e866d27e3e4ce10f8955589d3919cc4c8171861c001922  harsh/phone/phone_imu.csv
06abcc84660299e86125bfd243d63b10dd70e1bc2ac9d6270f4d1464ae1bd528  harsh/xsens/xsens_imu.csv
```

## Engines

The unmodified engine, commit `1a83c79`, and the frozen one, on the same events with the same
configuration as in [PROTOCOL.md](PROTOCOL.md): `PvtOnly`, no barometer, no die temperature, no mount,
no road matching, no speed input.

## Tunnel-1

All 36 runs again, with the scorer and the five marks of PROTOCOL.md unchanged.

## Urban drives

They have no long tunnel, so fixes are withheld from the engine. The windows are set by the clock alone:
60 s long, the first 120 s after the first fix, then one every 240 s, as long as 60 s of fixes follow.
A window counts if there is truth at its beginning and end. Every phone and receiver is run with both IMUs, with the
speed accuracy as sent (missing) and as 0.5 m/s. **Primary: Xiaomi 8 IMU, u-blox F9P, as sent**, as before.

"Receiver error" is the distance of a fix from the truth at its epoch.

| # | Claim | A run passes if |
| --- | --- | --- |
| 1 | Honest error radius | true error <= `hpl_m` at 99 % or more of the epochs in the windows |
| 2 | Drift within the published budget | exit error <= 200 m (RFC-0001 section 8, column (a), 60 s) in 95 % or more of the windows |
| 3 | Better than nothing | mean exit error over the windows below those of both baselines |
| 4 | Recovers | from 15 s after a window, error <= receiver error + 15 m at 95 % or more of the epochs |
| 5 | No false alarm | never `SuspectSpoof` or `ConfirmedSpoof` |
| 5a | No alarm against a good fix | no such alarm begins while the receiver error is below 15 m |

Mark 5 is as strict as before. In a street canyon a receiver may be off by 100 m, and refusing such a fix
is right although nobody is spoofing: 5a leaves that out. Also reported, without a mark: in how many
windows the heading was known at the start.

## The detector must not go blind

An engine that never raises an alarm would pass marks 5 and 5a. So attacks are added to the true
receiver logs of the primary run of each drive, one per run, starting 60, 300, 600, 900 and 1200 s after
the first fix, as far as the drive goes, without withheld windows:

- **Jump:** all positions 300 m further east from then on, true velocities.
- **Pull:** position drawn away to the east at 2 m/s for 120 s, with the reported velocity to match,
  then a constant 240 m.

| # | Claim | Passes if |
| --- | --- | --- |
| 6 | Jumps are caught | flagged within 10 s |
| 7 | Pulls are caught | flagged before the false position is 100 m off |
| 8 | Simulated attacks are still caught | `gekkzero bench`: no attack scenario is detected more than 1 s later than with `1a83c79`, and no clean scenario raises an alarm |

"Flagged" is `SuspectSpoof` or `ConfirmedSpoof` at or after the start of the attack. An alarm that was
already on when the attack began does not count.

Every mark is reported for every run, and a failed mark is reported as failed.

## Deviations

None in the rules. Two things they leave open, written down after the work on the development drives and
before a held-out drive was opened:

- A receiver may have a gap of its own around a window, so that fixes are missing for more than 60 s. The
  window is judged against 200 m all the same.
- An attack may begin in such a gap. The time to flag it counts from its beginning all the same, although
  no engine can see it before the fixes return.
