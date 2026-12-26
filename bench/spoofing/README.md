# Retest after fixing two spoofing faults

The marks were fixed before the engine was changed: [PROTOCOL.md](PROTOCOL.md). Engines: `1a83c79` (before
the tunnel fixes), `c15e9bd` (after them) and `1f02f54` (this fix). It was frozen before the recordings
that were kept aside were run, and is unchanged since.

**The recordings are real, the pulls and the hand are not.** On the Google drives the attack is added by
software. On Jammertest the attack is real, but the phone in the hand is simulated. No attack was recorded
in a moving car.

## Result

| | `1a83c79` | `c15e9bd` | `1f02f54` |
| --- | ---: | ---: | ---: |
| Google: pulls at 2 m/s caught in time | 18 of 30 | 12 of 30 | **22 of 30** |
| of those, on the 13 recordings kept aside | 7 | 5 | **9** |
| Google: jumps of 300 m caught | 26 of 30 | 30 of 30 | 30 of 30 |
| Google: recordings with a false alarm | 27 | 6 | 6 |
| Google: time in alarm, 14.9 h of driving | 7,458 s | 393 s | 298 s |
| Google: median error after a minute without GNSS | 439 m | 30.5 m | 30.5 m |
| Jammertest, hand: attacks later shown as `Nominal` | 4 of 8 | 7 of 8 | **0 of 8** |

The last row is the same for the sway used in development and for the two kept aside.

## Marks

| # | Mark | Result |
| --- | --- | --- |
| 1 | Slow pulls are caught | Pass on both halves: 13 of 17 (`1a83c79`: 11) and 9 of 13 (7) |
| 2 | Jumps are still caught | Pass: 30 of 30 |
| 3 | A refused position stays refused | Pass on Jammertest: 0 s in 72 runs with the hand, and 0 s at rest. **Not on the added pulls**, see below |
| 4 | No new false alarms | Pass: 6 recordings and 298 s, before 6 and 393 s |
| 5 | Dead reckoning is as good | Pass: Google 30.5 m and 20 of 30 recordings, as before; tunnel 259 m and 16 of 36 runs, as before; city drives 19.5 m and 28 of 108 runs, as before |
| 6 | Simulated benchmark and tests | Pass |

Mark 3 did not say which data it covers. Read strictly it fails on the Google pulls: there, a false position
that has not been noticed yet is `Nominal`, more than 50 m off and outside the stated radius for 961 s in
total (`c15e9bd`: 2,165 s), in 25 of 30 recordings with either engine. In most it is 2 to 5 s before the
alarm, in 11 it is 31 to 96 s.

## What is still missed

- 7 of 30 pulls at 2 m/s are never noticed while they last, and one more too late.
- A pull that starts gently. If its speed grows to 2 m/s over 20 s instead of at once, 4 of 30 are caught in
  time (`c15e9bd`: 3). This was tried after the freeze and is not part of the protocol.
- With the simulated hand the alarm comes within 10 s of the false position in 18 of 24 runs, as with
  `c15e9bd` (`1a83c79`: 21). It is late in 1.8.1 and 3.4.4. The position was not shown as `Nominal` meanwhile.
- 23 of 26 attacks added to the UrbanNav city drives are caught in time, exactly as before.

## What got worse

- **After an attack, a phone that is not driven stays in alarm for longer.** Without driving or `OSNMA` it
  cannot prove that the signal is true again, and waits up to 30 minutes. In 1.8.1 the true signal is refused
  or marked as unproven for about 1,440 s, with `c15e9bd` for 9 s. At rest it is the same in this recording
  (about 1,590 s, before 11 s), and shorter in others: 3.2.10 557 s (38 s), 2.2.2 152 s (10 s),
  1.4.6 133 s (8 s).
- Some city runs with poor receivers. With the u-blox M8T (GPS, GLONASS, QZSS) on Deep-Urban-1 one run is in alarm for
  1,264 s (before 281 s), and the Note 8 on Medium-Urban-1 has a useful position for 13 % of the time after
  the withheld minutes (before 74 %). Others improved, and over all 108 runs the time in alarm fell from a
  mean of 390 s to 341 s.
- One more Google recording has a short false alarm (3.9 s) in the test with withheld minutes: 7 of 30, before 6.
- An IMU sample costs about 1.8 times as much, and `GekkZeroEngine` takes 51 kB instead of 44 kB.

## What this does not show

- All of these recordings had been scored with the earlier engines, so those kept aside were not tuned on,
  but are not unseen either.
- Nothing about a real attack on a moving car, and nothing about a real phone in a real hand.
- 30 recordings are 13 drives: phones of one drive share car and road.

## Files

- [google.csv](google.csv): all three engines on the 30 Google recordings
- [jammertest-hand.csv](jammertest-hand.csv): all three engines, three sways, three seeds
- [jammertest-rest.csv](jammertest-rest.csv): `1f02f54` with the phone at rest. Ten seeds gave the same, so one is listed
- [urbannav-tunnel.csv](urbannav-tunnel.csv), [urbannav-city.csv](urbannav-city.csv),
  [urbannav-attacks.csv](urbannav-attacks.csv): `1f02f54`. `c15e9bd` is in [bench/urbannav](../urbannav)

UrbanNav can be rerun with [bench/urbannav](../urbannav). The programs for the Google and Jammertest
recordings are not part of this repository yet.
