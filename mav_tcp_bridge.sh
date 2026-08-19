#!/bin/bash
# Start / stop FC UART7 <-> TCP telem bridge for Mission Planner
UART=/dev/ttyS7
PORT=5760
LOG=/tmp/mav_tcp_bridge.log
PIDF=/tmp/mav_tcp_bridge.pid

cmd=${1:-start}

stop_bridge() {
  if [ -f "$PIDF" ]; then
    kill "$(cat "$PIDF")" 2>/dev/null || true
    rm -f "$PIDF"
  fi
  pkill -f 'mav_tcp_bridge.py' 2>/dev/null || true
  pkill -f 'ntrip_rtcm_inject.py' 2>/dev/null || true
  sleep 1
  echo "stopped"
}

case "$cmd" in
  stop)
    stop_bridge
    ;;
  start|restart)
    stop_bridge
    nohup python3 -u /home/firefly/mav_tcp_bridge.py --uart "$UART" --baud 115200 --port "$PORT" \
      >"$LOG" 2>&1 &
    echo $! >"$PIDF"
    sleep 1
    echo "started pid=$(cat $PIDF) uart=$UART tcp=0.0.0.0:$PORT"
    echo "log: $LOG"
    tail -5 "$LOG" || true
    ;;
  status)
    pgrep -af mav_tcp_bridge || echo "not running"
    fuser "$UART" 2>&1 || true
    tail -10 "$LOG" 2>/dev/null || true
    ;;
  *)
    echo "usage: $0 {start|stop|status|restart}"
    exit 1
    ;;
esac
