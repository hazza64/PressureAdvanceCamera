#!/bin/sh
cd "$(dirname "$0")" && exec .venv/bin/python pa_nc_calibrate.py --conf conf/pa_nc.conf "$@"
