#!/usr/bin/env bash
# usage: waitlog.sh file pattern [seconds]
for i in $(seq 1 $(( ${3:-500} / 3 ))); do
  grep -q "$2" "$1" 2>/dev/null && break
  sleep 3
done
tail -6 "$1"
