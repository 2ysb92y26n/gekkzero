# Protocol: retest after fixing two spoofing faults

Written before any change to the engine. Later changes go under "Deviations".

## Question

Two tests of `c15e9bd` found faults that were not known when it was made:

1. **Slow pulls.** On 30 Google phone recordings a pull at 2 m/s was flagged in time in 12, with the
   older `1a83c79` in 18.
2. **Accepting a false position after refusing it.** On the FGI Jammertest 2025 recordings, with a simulated
   phone swaying in a hand, 7 of the 8 recordings in which the receiver was led away ended with the false
   position shown as `Nominal`, with `1a83c79` 4 of 8.

Are both fixed, and are the gains of `c15e9bd` still there?

## Data

| Data | Use |
| --- | --- |
| Google phone drives of 7 days or routes: 05-14-1, 05-21-1, 05-29-1, 06-04-1, 06-05-2, 07-08-1, 09-04-SF-1 (17 recordings) | Development |
| The other 6 Google drives (13 recordings) | Kept aside until the engine is frozen |
| Jammertest 2025, the hand with seeds 0 to 2 | Development |
| Jammertest 2025, a hand that sways otherwise (0.4 Hz with 4 cm, 1.3 Hz with 1 cm), seeds 100 to 102 | Kept aside |
| UrbanNav: Tunnel-1 and the city drives | Regression |

The figures of `c15e9bd` on all of this are known, so what is kept aside was not tuned on, but is not unseen.
Phones of one drive share car and road, so the split is by drive.

## Marks

| # | Claim | Passes if |
| --- | --- | --- |
| 1 | Slow pulls are caught | flagged before the false position is 100 m off, on at least as many recordings as with `1a83c79`, on both halves |
| 2 | Jumps are still caught | flagged within 10 s, on no fewer recordings than with `c15e9bd` |
| 3 | A refused position stays refused | in no recording `Nominal` with an error above 50 m and above the stated radius |
| 4 | No new false alarms | Google drives, nothing withheld: recordings with an alarm on a good fix and time in alarm no higher than with `c15e9bd` |
| 5 | Dead reckoning is as good | Google and UrbanNav: median error after the withheld minutes, and recordings that pass every mark, no worse than with `c15e9bd` |
| 6 | The simulated benchmark and the tests of the engine pass | as in RETEST.md, mark 8 |

Each mark is reported whether it passes or not. Attacks, windows and scores are those of the earlier
protocols, unchanged.

## What this cannot show

The pulls are added by software, and the hand is simulated. No attack here was recorded in a moving car.
