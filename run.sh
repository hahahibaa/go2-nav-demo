#!/usr/bin/env bash
# usage: run.sh script.py [args]   (runs inside the venv, prints last 40 lines)
cd "$(dirname "$0")"
source venv/bin/activate
python "$@" 2>&1 | tail -${TAILN:-40}
