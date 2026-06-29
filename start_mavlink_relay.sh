#!/bin/sh
export GCS_HOST="${GCS_HOST:-192.168.137.1}"
export MAVLINK_UDP_PORT="${MAVLINK_UDP_PORT:-14550}"
export MAVLINK_TCP_PORT="${MAVLINK_TCP_PORT:-5760}"

pkill -f mavlink_relay.py 2>/dev/null
pkill -f flight_controller.py 2>/dev/null
sleep 1

exec python3 /home/mavlink_relay.py --gcs "$GCS_HOST" --udp-port "$MAVLINK_UDP_PORT" --tcp-port "$MAVLINK_TCP_PORT"
