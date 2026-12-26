# GekkZero on a real tunnel drive

`UrbanNav-HK-Tunnel-1`: 400 s and 3.2 km through Hong Kong's Cross-Harbour Tunnel, recorded on
2021-05-18 with a Xiaomi 8 phone, an Xsens IMU, nine GNSS logs and a NovAtel SPAN-CPT reference.
The pass marks were fixed in [PROTOCOL.md](PROTOCOL.md) before the data was opened. Every run is in
[results.csv](results.csv).

**The engine does not pass.** The primary run (phone IMU, u-blox F9P) fails all five marks: 1,657 m off
after 152 s without GNSS, and a false `ConfirmedSpoof` later in the open.

| Mark | As sent (18 runs) | Speed accuracy 0.5 m/s (18 runs) |
| --- | ---: | ---: |
| 1 Honest radius | 8 | 10 |
| 2 Drift within RFC-0001 budget | 11 | 11 |
| 3 Better than both baselines | 1 | 3 |
| 4 Recovers | 4 | 5 |
| 5 No false alarm | 7 | 0 |

Only one run passes all five: Xsens IMU with the Samsung Note 8, as sent.

## Reproduce

Download into one folder: `phone_imu_tunnel_1.csv` as `phone/phone_imu.csv`,
`xsense_imu_tunnel_1.csv` as `xsens/xsens_imu.csv`, `UrbanNav_tunnel_GT_raw.txt` as `gt/gt.txt`, and the
files of the GNSS folder into `gnss/`. The links are in the
[dataset's README](https://github.com/IPNL-POLYU/UrbanNavDataset#urbannav-hk-tunnel-1) (MIT license).
Then, with Rust, Python 3 and NumPy:

```bash
bench/urbannav/run.sh DATA_DIR OUT_DIR
```
