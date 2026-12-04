#!/usr/bin/env bash
# Run a dataflow so that one Ctrl-C stops it cleanly, however many SIGINTs the terminal sends.
#
#   tools/run_real.sh <flow>.gen.yml [dora run options, e.g. --stop-after 10s] [--log FILE]
#
# Why: dora exits at once on its second SIGINT and kills every node, so the arm node never lowers the arm and
# disables the motors. Some terminals deliver one Ctrl-C press as several SIGINTs about 0.2 s apart (README,
# "Rendered flows on the real arm"). This script starts `dora run` in its own session, so the terminal's Ctrl-C
# reaches only this script; the first SIGINT, SIGTERM or SIGHUP it gets is forwarded to `dora run` as one SIGINT,
# every later one is ignored. Nothing here escalates: if the run does not end, the 48 V switch is the stop.
# --log FILE appends everything `dora run` prints to FILE as well (do not pipe this script into tee: a plain tee
# dies on the Ctrl-C and takes the output with it).
set -u

LOG=""
ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --log) [ $# -ge 2 ] || { echo "run_real.sh: --log needs a file" >&2; exit 2; }; LOG=$2; shift 2 ;;
        *) ARGS+=("$1"); shift ;;
    esac
done
if [ ${#ARGS[@]} -lt 1 ] || [ ! -f "${ARGS[0]}" ]; then
    echo "usage: tools/run_real.sh <flow>.gen.yml [dora run options] [--log FILE]" >&2
    exit 2
fi
command -v setsid >/dev/null || { echo "run_real.sh: setsid not found (util-linux)" >&2; exit 2; }

say() { if [ -n "$LOG" ]; then echo "[run_real] $*" | tee -a "$LOG" >&2; else echo "[run_real] $*" >&2; fi; }

if [ -n "$LOG" ]; then
    setsid dora run "${ARGS[@]}" < /dev/null > >(tee -ia "$LOG") 2>&1 &
else
    setsid dora run "${ARGS[@]}" < /dev/null &
fi
DORA_PID=$!
say "dora run started (pid $DORA_PID); press Ctrl-C ONCE to stop, then wait for '[b601_rs] motors disabled'"

SIGNALS=0
on_signal() {
    SIGNALS=$((SIGNALS + 1))
    if [ "$SIGNALS" -eq 1 ]; then
        say "$1: forwarded to dora run as one SIGINT; wait for '[b601_rs] motors disabled'"
        kill -INT "$DORA_PID" 2>/dev/null
    else
        say "$1 #$SIGNALS ignored: dora run is already stopping. To abort: support the arm and cut the 48 V"
    fi
}
trap 'on_signal SIGINT' INT
trap 'on_signal SIGTERM' TERM
trap 'on_signal SIGHUP' HUP

# wait returns early whenever a trapped signal arrives; keep waiting until dora run has really exited
while kill -0 "$DORA_PID" 2>/dev/null; do
    wait "$DORA_PID"
done
wait "$DORA_PID" 2>/dev/null
STATUS=$?
trap - INT TERM HUP
sleep 0.2  # let tee flush
say "dora run exited $STATUS"
exit "$STATUS"
