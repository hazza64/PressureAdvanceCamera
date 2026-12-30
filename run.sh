#!/bin/sh
# pa_nc launcher.
#
# MUST background the run when invoked from Klipper's RUN_SHELL_COMMAND:
# that extension blocks the gcode queue until the process exits, while
# pa_nc_calibrate.py drives gcode over HTTP and waits for those commands
# to run — synchronous invocation deadlocks (script waits for Klipper,
# Klipper waits for the script). Direct invocation from a shell works
# either way; backgrounding just means progress goes to the log file.
cd "$(dirname "$0")" || exit 1
LOG="$HOME/printer_data/logs/pa_nc.log"
echo "=== $(date -Is) pa_nc start: $* ===" >> "$LOG"
nohup .venv/bin/python -u pa_nc_calibrate.py --conf conf/pa_nc.conf "$@" >> "$LOG" 2>&1 &
echo "pa_nc started in background (pid $!). Progress: tail -f $LOG"
