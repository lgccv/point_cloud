#!/bin/bash

echo "=== 启动CPU密集型程序并进行监控演示 ==="
echo ""

# 启动程序
cd /home/standard/code/pcl/c_plus_plus/build
echo "正在启动CPU密集型程序..."
echo "" | ./cpu_intensive &
PID=$!

echo "程序已启动，PID: $PID"
echo "等待2秒让程序完全启动..."
sleep 2

echo ""
echo "=== 方法1: 使用 ps 查看CPU使用率 ==="
ps aux | grep cpu_intensive | grep -v grep

echo ""
echo "=== 方法2: 使用 top 查看详细信息 ==="
echo "运行5秒的top监控..."
timeout 5 top -b -d 1 -p $PID | tail -15

echo ""
echo "=== 方法3: 使用 pidstat 查看统计 ==="
echo "运行5秒的pidstat监控..."
pidstat -u -p $PID 1 5

echo ""
echo "程序将在约50秒后自动停止"
echo ""
echo "如果要立即停止程序，运行: kill $PID"
echo ""
echo "=== 其他监控命令 ==="
echo "实时htop: htop -p $PID"
echo "perf热点: sudo perf top -p $PID"
echo "perf记录: sudo perf record -g -p $PID sleep 10 && sudo perf report"
