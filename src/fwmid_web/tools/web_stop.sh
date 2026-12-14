#!/bin/bash
# 停掉 web_start.sh 开的网页客户端（按进程组停，不影响导航）
PID=~/.ros/fwmid_web.pid
[ -f $PID ] || { echo "没有记录（没在跑）"; exit 0; }
kill -INT -- -$(cat $PID) 2>/dev/null; sleep 3; kill -0 -- -$(cat $PID) 2>/dev/null && kill -TERM -- -$(cat $PID); rm -f $PID; echo "已停"
