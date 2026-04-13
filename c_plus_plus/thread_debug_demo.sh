#!/bin/bash

echo "=== 多线程调试工具演示 ==="
echo ""

# 启动程序
cd /home/standard/code/pcl/c_plus_plus/build
echo "正在后台启动CPU密集型程序..."
nohup bash -c "echo '' | ./cpu_intensive" > /tmp/cpu_intensive.log 2>&1 &
sleep 3

PID=$(pgrep cpu_intensive)

if [ -z "$PID" ]; then
    echo "程序启动失败"
    exit 1
fi

echo "程序已启动，PID: $PID"
echo ""

echo "=== 1. 使用 ps 查看线程 ==="
ps -T -p $PID
echo ""

echo "=== 2. 查看线程数量 ==="
cat /proc/$PID/status | grep Threads
echo ""

echo "=== 3. 查看所有线程ID ==="
ls -1 /proc/$PID/task/
echo ""

echo "=== 4. 使用 top 查看线程 (5秒) ==="
timeout 5 top -H -b -d 1 -p $PID | grep cpu_intensive | head -20
echo ""

echo "=== 5. 使用 pstack 查看调用栈 ==="
if command -v pstack &> /dev/null; then
    pstack $PID | head -50
else
    echo "pstack 未安装，可以用: sudo apt install pstack"
    echo "或使用 gdb 替代："
    gdb -batch -ex "thread apply all bt" -p $PID 2>/dev/null | head -100
fi
echo ""

echo "=== 6. 线程CPU使用率 ==="
pidstat -t -p $PID 1 3
echo ""

echo "=== 其他有用的调试命令 ==="
echo ""
echo "GDB 调试："
echo "  gdb -p $PID"
echo "  (gdb) info threads"
echo "  (gdb) thread apply all bt"
echo ""
echo "Valgrind 检测线程问题："
echo "  valgrind --tool=helgrind ./cpu_intensive"
echo ""
echo "strace 跟踪系统调用："
echo "  strace -f -p $PID"
echo ""
echo "perf 性能分析："
echo "  sudo perf record -g -p $PID sleep 10"
echo "  sudo perf report"
echo ""

echo "程序将继续运行，使用 kill $PID 停止"
