#!/bin/sh
# Runs every IMU with every receiver: run.sh DATA_DIR OUT_DIR
# DATA_DIR holds phone/phone_imu.csv, xsens/xsens_imu.csv, gt/gt.txt and gnss/*.nmea.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
data=$(cd "$1" && pwd)
mkdir -p "$2"
out=$(cd "$2" && pwd)
cd "$here/../.."
cargo build --release -q -p gekkzero-replay --example score_events
export here data out
one() {
    name="$1.$2.$4"
    python3 -I "$here/convert.py" "$data/$1/$1_imu.csv" "$3" "$out/$name.jsonl" $5 >/dev/null
    target/release/examples/score_events "$out/$name.jsonl" >"$out/$name.csv" 2>"$out/$name.log"
    python3 -I "$here/score.py" "$data/gt/gt.txt" "$out/$name.jsonl" "$out/$name.csv" \
        --series "$out/$name.series.csv" >"$out/$name.json"
    rm "$out/$name.jsonl"
}
for imu in phone xsens; do
    for nmea in "$data"/gnss/*.nmea; do
        receiver=$(basename "$nmea" .nmea | sed 's/^20210518\.tunnel\.cht\.//')
        one "$imu" "$receiver" "$nmea" as-sent "" &
        one "$imu" "$receiver" "$nmea" speed-0.5 "--speed-acc 0.5" &
        wait
    done
done
