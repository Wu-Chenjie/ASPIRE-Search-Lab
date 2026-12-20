#!/usr/bin/env bash
# Run the Depot 07 integration on the team's WSL/Jazzy machine.
set -eo pipefail
repo="$(cd "$(dirname "$0")/../.." && pwd)"
assets="$(realpath "${1:?Usage: run_depot07.sh ASSET_DIR NATIVE_WS OUTPUT_DIR}")"
native="$(realpath "${2:?Supply the native RACER workspace}")"
out="$(realpath -m "${3:?Supply a new output directory outside the repository}")"
case "$out/" in
    "$repo/"*|"$assets/"*) echo "Output must be outside the repository and asset pack." >&2; exit 1 ;;
esac
sim_seconds=${ASPIRE_SIM_SECONDS:-1800}
if [[ ! "$sim_seconds" =~ ^[1-9][0-9]*$ ]]; then
    echo "ASPIRE_SIM_SECONDS must be a positive integer." >&2
    exit 1
fi
# Allow slower-than-target simulation and leave time for supervised shutdown.
wall_watchdog=$((4 * sim_seconds))
# Existing explicit YOLO weight/manifest invocations keep selecting their backend.
detector=${ASPIRE_DETECTOR:-rfdetr-seg-nano}
if [[ -z "${ASPIRE_DETECTOR:-}" && -n "${ASPIRE_SEG_WEIGHTS:-}${ASPIRE_DETECTOR_MANIFEST:-}" ]]; then
    detector=yolo11n-seg
fi
seg_site=/opt/aspire/venvs/seg/lib/python3.12/site-packages
case "$detector" in
    rfdetr-seg-nano)
        default_weights=/opt/aspire/assets/rf-detr-seg-nano.pt
        detector_path=/opt/aspire/venvs/rfdetr/packages:/opt/aspire/venvs/rfdetr/cuda:$seg_site
        export HF_HUB_OFFLINE=1 HF_HUB_DISABLE_TELEMETRY=1 TRANSFORMERS_OFFLINE=1
        ;;
    yolo11n-seg)
        default_weights=/opt/aspire/assets/yolo11n-seg.pt
        detector_path=$seg_site
        ;;
    *) echo "Unsupported Depot 07 detector: $detector" >&2; exit 1 ;;
esac
detector_args=(--detector "$detector" --segmentation-weights "$(realpath -m "${ASPIRE_SEG_WEIGHTS:-$default_weights}")"
               --detector-python-path "${ASPIRE_DETECTOR_PYTHON_PATH:-$detector_path}")
if [[ -n "${ASPIRE_DETECTOR_MANIFEST:-}" ]]; then
    detector_args+=(--detector-manifest "$(realpath -m "$ASPIRE_DETECTOR_MANIFEST")")
fi

# The existing runner uses fixed local GUI and DDS ports.
exec 3>/tmp/aspire-sitl.lock
if ! flock -n 3 || ps -eo comm= | grep -E '^(Xvfb|gz sim|gz-sim|px4|MicroXRCEAgent|exploration_nod)$' >/dev/null; then
    echo "Another SITL or Xvfb session is running." >&2
    exit 1
fi
backing_free() { df -B1 --output=avail /mnt/i | tail -1; }
if (( $(backing_free) < 6400000000 )); then
    echo "Depot 07 needs at least 6.4 GB free on the WSL backing drive (/mnt/i)." >&2
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source /opt/aspire/build/ros-ws/install/setup.bash
source "$native/install/local_setup.bash"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$repo:$repo/src:$repo/src/annual_planner/src:/opt/aspire/venvs/analysis/lib/python3.12/site-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="/opt/aspire/build/gz-sensors8-clock/lib:/opt/aspire/build/agent-install/lib:${LD_LIBRARY_PATH:-}"
export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/aspire/engineering/dds-local.xml
export GZ_IP=127.0.0.1 LP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export RACER_CPU_PROFILE=render3-perception2-px4reserved RACER_EXECUTION_SAFETY=1
export RACER_PX4_LOGGER_TOPICS=/opt/aspire/engineering/logger-topics.txt
export RACER_REFERENCE_NATIVE_PREFIX="$native/install/racer_core"
export ASPIRE_NATIVE_MAP_DIRECT_DDS=1
export ASPIRE_KNOWN_TRANSIT=1 ASPIRE_FRONTIER_STEPS=1 ASPIRE_NATIVE_COLLISION_STOP=1
export YOLO_CONFIG_DIR="$out/yolo-settings"
ulimit -c 0

(cd "$assets" && sha256sum -c SHA256SUMS --quiet)
mkdir -p "$(dirname "$out")"
mkdir "$out"
cd "$repo"
python3 -B -m tools.flight.build_gazebo_guard "$out/gazebo-guard"
export RACER_GZ_SHUTDOWN_GUARD="$out/gazebo-guard/libgz_sensor_stop_guard.so"
scene_evidence_args=()
flight_evidence_args=()
guidance=(--bearing-bias)
if [[ -n "${ASPIRE_STATIC_SETTINGS:-}" ]]; then
    case "${ASPIRE_ARM:?Set baseline or guided}" in
        baseline) guidance=() ;;
        guided) ;;
        *) echo "Invalid static arm" >&2; exit 1 ;;
    esac
    flight_evidence_args+=(--static-guidance-settings "$ASPIRE_STATIC_SETTINGS" --require-static-pair
                           --record-debug-evidence --seed "${ASPIRE_SEED:?Set the paired seed}")
elif [[ "${ASPIRE_FULL_EVIDENCE:-0}" != 1 ]]; then
    scene_evidence_args+=(--link-meshes)
    flight_evidence_args+=(--compact-evidence)
fi
prepared="$out/scene"
if [[ -n "${ASPIRE_STATIC_SETTINGS:-}" && -n "${ASPIRE_PREPARED:-}" ]]; then
    prepared="$ASPIRE_PREPARED"
else
    if [[ "${ASPIRE_NEGATIVE:-0}" == 1 ]]; then scene_evidence_args+=(--negative); fi
    python3 -B -m tools.scenarios.depot07 --assets "$assets" --output "$prepared" --camera-fps "${ASPIRE_CAMERA_FPS:-60}" "${scene_evidence_args[@]}"
fi

printf 'RViz during the run: http://127.0.0.1:18680/vnc.html?autoconnect=true&resize=scale\n'
printf 'Launch log: %s\n' "$out/launch.log"
# Floor 1/60 s to whole nanoseconds so both 16,666,666 and 16,666,667 ns frames qualify.
timeout -s INT -k 45s "$((wall_watchdog + 70))s" python3 -B -m tools.flight.run \
    --prepared "$prepared" --output "$out/run" \
    --external /planner/external --px4-build /opt/aspire/build/px4-sitl \
    --confirmation-mode registry \
    "${detector_args[@]}" "${flight_evidence_args[@]}" \
    --stop-and-plan --recover-no-path "${guidance[@]}" --rviz --sim-real-time-factor "${ASPIRE_SIM_REAL_TIME_FACTOR:-0.42}" \
    --min-rgb-period-s "${ASPIRE_MIN_RGB_PERIOD_S:-0.016666666}" --map-projection-stride "${ASPIRE_MAP_PROJECTION_STRIDE:-4}" \
    --budget-clock sim --seconds "$sim_seconds" --wall-watchdog-seconds "$wall_watchdog" \
    > "$out/launch.log" 2>&1 &
run_pid=$!
trap 'kill -INT "$run_pid" 2>/dev/null || true' INT TERM
while kill -0 "$run_pid" 2>/dev/null; do
    if (( $(backing_free) < 4200000000 )); then
        echo "Stopping SITL before the WSL backing drive fills." >&2
        kill -INT "$run_pid"
        break
    fi
    sleep 4 || :
done
status=0
wait "$run_pid" || status=$?
printf '%s\n' "$status" > "$out/exit-code.txt"
exit "$status"
