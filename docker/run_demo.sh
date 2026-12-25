#!/usr/bin/env bash
# Explore each world RUNS times and compare with the paper. See the Dockerfile header for the variables.
set -eo pipefail
source /catkin_ws/devel/setup.bash
source /usr/share/gazebo/setup.sh
source /catkin_ws/src/uav_simulator/gazeboSetup.bash
export GAZEBO_MODEL_DATABASE_URI=""
here=$(dirname "$(readlink -f "$0")")
out=${OUT_DIR:-$(mktemp -d)}
settings=${SETTINGS:-paper}
export HOME
HOME=$(mktemp -d)

for world in ${WORLDS:-office}; do
    for run in $(seq 1 "${RUNS:-1}"); do
        xvfb-run -a -s "-screen 0 1280x1024x24" python3 "$here/explore.py" --world "$world" --settings "$settings" \
            --speed "${SPEED:-1.0}" --out "$out/${settings}_${world}_$run" \
            || echo "[demo] $world run $run did not finish"
    done
done
python3 "$here/summarise.py" "$out" --settings "$settings" --runs "${RUNS:-1}" --worlds ${WORLDS:-office}
