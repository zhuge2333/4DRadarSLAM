#!/usr/bin/env bash
# Downloads the authors' car park recording (3.7 GB) and its ground truth from the public Google
# Drive folder linked in the README. No account needed. Usage: docker/fetch_data.sh <data dir>
set -euo pipefail
dir="${1:?usage: fetch_data.sh <data dir>}"
mkdir -p "$dir"
base="https://drive.usercontent.google.com/download?export=download&confirm=t&id="
curl -fL -C - --retry 20 --retry-delay 10 -o "$dir/cp_2022-02-26.bag" "${base}1LpMG5ii6hEdWXQq4P1zpX4P5FnVEez6y"
curl -fL --retry 20 --retry-delay 10 -o "$dir/gt_odom.txt" "${base}1LVtHzs4_v2vGdYDCIJNelxRxkEWQzW-5"
