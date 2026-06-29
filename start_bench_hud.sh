#!/bin/sh
pkill -f mavlink_relay.py 2>/dev/null
pkill -f blue_line_viewer.py 2>/dev/null
pkill -f bench_hud.py 2>/dev/null
pkill -f test_line 2>/dev/null
pkill -f test_motor 2>/dev/null
sleep 1
exec python3 /home/bench_hud.py --auto
