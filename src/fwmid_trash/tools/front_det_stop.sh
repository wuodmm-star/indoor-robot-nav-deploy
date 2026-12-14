#!/bin/bash
# 停 front_det_start.sh 开的识别（按进程组；摄像头随之释放）
PID=~/.ros/front_det.pid
[ -f $PID ] || { echo "没有记录（没在跑）"; exit 0; }
kill -INT -- -$(cat $PID) 2>/dev/null; sleep 3; kill -0 -- -$(cat $PID) 2>/dev/null && kill -TERM -- -$(cat $PID); rm -f $PID; echo "已停"
