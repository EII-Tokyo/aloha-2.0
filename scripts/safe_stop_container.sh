#!/usr/bin/env bash
set -eu

if [ "$#" -gt 1 ]; then
    echo "usage: $0 [container-name]" >&2
    exit 2
fi

container_name="${1:-aloha2-collect}"
if [ -z "$container_name" ]; then
    echo "container name must not be empty" >&2
    exit 2
fi

container_ids="$(
    docker ps -a \
        --filter "name=^/${container_name}$" \
        --format '{{.ID}}'
)"
container_count="$(
    printf '%s\n' "$container_ids" | awk 'NF {count++} END {print count+0}'
)"
if [ "$container_count" -ne 1 ]; then
    echo "expected exactly one container named ${container_name}; found ${container_count}" >&2
    exit 2
fi
container_id="$container_ids"

running="$(
    docker inspect --format '{{.State.Running}}' "$container_id"
)"
if [ "$running" != "true" ]; then
    echo "container ${container_name} is not running" >&2
    exit 2
fi

recorder_pids="$(
    docker exec "$container_id" \
        pgrep -f 'python3 .*record_episodes_copy.py' || true
)"
recorder_count="$(
    printf '%s\n' "$recorder_pids" | awk 'NF {count++} END {print count+0}'
)"
if [ "$recorder_count" -ne 1 ]; then
    echo "expected exactly one recorder PID; found ${recorder_count}" >&2
    exit 2
fi
recorder_pid="$recorder_pids"

echo "requesting fail-safe recorder shutdown: container=${container_name} pid=${recorder_pid}"
docker exec "$container_id" kill -INT "$recorder_pid"

elapsed=0
while [ "$elapsed" -lt 180 ]; do
    state="$(
        docker exec "$container_id" python3 -c \
            'import json; print(json.load(open("/tmp/aloha_recorder_safety.json", encoding="utf-8"))["state"])' \
            2>/dev/null || true
    )"
    case "$state" in
        SAFE_TO_STOP)
            echo "all arms verified sleep; stopping container ${container_name}"
            docker stop --time 120 "$container_id"
            exit 0
            ;;
        UNSAFE_HOLD)
            echo "refusing to stop: recorder entered UNSAFE_HOLD" >&2
            echo "restore robot feedback, then request explicit retry from the recorder" >&2
            exit 3
            ;;
        RUNNING|RECOVERY_IN_PROGRESS|"")
            ;;
        *)
            echo "waiting: unknown safety state '${state}'" >&2
            ;;
    esac
    sleep 1
    elapsed=$((elapsed + 1))
done

echo "refusing to stop: no SAFE_TO_STOP state after 180 seconds" >&2
exit 4
