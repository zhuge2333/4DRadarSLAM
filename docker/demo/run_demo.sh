#!/usr/bin/env bash
set -eo pipefail
source /catkin_ws/devel/setup.bash
exec python3 "$(dirname "$0")/run_demo.py"
