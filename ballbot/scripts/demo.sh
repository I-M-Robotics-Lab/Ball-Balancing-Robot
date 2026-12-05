#!/usr/bin/env bash
# Demo launcher: one command per demo. Stops a running balancer first, then starts the chosen one in the
# background with the debug stream on :8000.
#
#   scripts/demo.sh balance   hold the ball at the centre
#   scripts/demo.sh circle    balance, then 3, 2, 1 and 10 laps on the 5 cm circle (config/trajectory.json)
#   scripts/demo.sh bounce    (not built yet)
#   scripts/demo.sh stop      stop the running demo
#
# Start with the plate empty (startup calibration tilts it), put the ball on after "[AUTOCAL] applied".
# Log: /tmp/run.log   trace: /tmp/trace.csv   stream: http://<pi>:8000/
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mode="${1:-}"

stop_running() {
  if pgrep -f "ballbot[.]runtime[.]main" >/dev/null; then
    pkill -INT -f "ballbot[.]runtime[.]main" || true
    for _ in $(seq 50); do pgrep -f "ballbot[.]runtime[.]main" >/dev/null || return 0; sleep 0.1; done
    echo "[demo] the old run did not stop in 5 s" >&2; exit 1
  fi
}

case "$mode" in
  balance|circle) ;;
  stop) stop_running; echo "[demo] stopped"; exit 0 ;;
  bounce) echo "[demo] bounce is not built yet" >&2; exit 2 ;;
  *) echo "usage: $0 balance|circle|bounce|stop" >&2; exit 2 ;;
esac

stop_running
BALLBOT_MODE="$mode" BALLBOT_TRACE=/tmp/trace.csv BALLBOT_HW=1 BALLBOT_DEBUG=1 BALLBOT_STREAM_PORT=8000 \
  PYTHONPATH=src setsid -f .venv/bin/python -u -m ballbot.runtime.main > /tmp/run.log 2>&1 < /dev/null
echo "[demo] $mode started; log /tmp/run.log, stream http://$(hostname -I 2>/dev/null | awk '{print $1}'):8000/"
