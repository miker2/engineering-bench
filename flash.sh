#!/usr/bin/env bash
# Build motor_tester, upload it to the Duemilanove and open the serial monitor.
# Usage: ./flash.sh [port]     (NO_MONITOR=1 skips the monitor)
set -euo pipefail

port=${1:-/dev/ttyUSB0}
sketch=$(dirname "$(readlink -f "$0")")/motor_tester

if [[ ! -e $port ]]; then
  echo "$port not found. Is the Arduino plugged in?" >&2
  exit 1
fi
if [[ ! -r $port || ! -w $port ]]; then
  echo "No permission to use $port. See 'Port access' in README.md." >&2
  exit 1
fi

# Duemilanoves came with either chip, and each needs a different upload speed.
uploaded=
for cpu in atmega328 atmega168; do
  fqbn=arduino:avr:diecimila:cpu=$cpu
  echo "== Trying $cpu"
  arduino-cli compile -b "$fqbn" "$sketch"
  if arduino-cli upload -b "$fqbn" -p "$port" "$sketch"; then
    uploaded=1
    break
  fi
done
if [[ -z $uploaded ]]; then
  echo "Upload failed for both chip types." >&2
  exit 1
fi

if [[ -z ${NO_MONITOR:-} ]]; then
  echo "== Type a command and press Enter. Ctrl-C quits."
  exec arduino-cli monitor -p "$port" -c baudrate=115200
fi
