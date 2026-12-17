#!/usr/bin/env bash
# Start/stop only the web instance managed by this script. No boot-time changes.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "${JDBOT_WS:-$HOME/jdbot_ws}"
exec 9>jdbot_web.lock
flock -n 9 || { echo "另一个服务操作正在进行"; exit 1; }
pid=$(cat jdbot_web.pid 2>/dev/null || true)
running() {
  [[ $pid =~ ^[1-9][0-9]*$ && /proc/$pid/exe -ef install/jdbot_web/lib/jdbot_web/jdbot_web ]] ||
    [[ $pid =~ ^[1-9][0-9]*$ && -r /proc/$pid/exe && $(readlink "/proc/$pid/exe") == "$PWD/install/jdbot_web/lib/jdbot_web/jdbot_web (deleted)" ]]
}
case "${1:-status}" in
  start)
    if running; then echo "服务正在运行，PID $pid"; exit 0; fi
    nohup setsid "$here/run.sh" </dev/null >>jdbot_web.log 2>&1 9>&- &
    pid=$!
    echo "$pid" >jdbot_web.pid
    for _ in {1..150}; do
      sleep .2
      kill -0 "$pid" 2>/dev/null || break
      if running; then
        sleep 1
        running || break
        echo "服务已启动，PID $pid"
        tail -n 15 jdbot_web.log | grep '^http://' || true
        exit 0
      fi
    done
    tail -n 15 jdbot_web.log
    exit 1
    ;;
  stop)
    if ! running; then echo "服务未运行"; exit 0; fi
    kill -TERM "$pid"
    for _ in {1..100}; do
      sleep .15
      if ! running; then rm -f jdbot_web.pid; echo "服务已停止"; exit 0; fi
    done
    echo "进程尚未退出，请检查 $PWD/jdbot_web.log"
    exit 1
    ;;
  status)
    if running; then echo "服务正在运行，PID $pid"; else echo "服务未运行"; exit 1; fi
    ;;
  *) echo "用法: $0 {start|stop|status}"; exit 2 ;;
esac
