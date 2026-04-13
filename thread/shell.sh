#!/bin/bash  
echo $PATH
echo "hello world"
# 定义变量
COUNT=3
echo $COUNT
A=`echo $COUNT`   # 提取命令执行后的输出结果
echo $A
B=$(echo $COUNT)
echo $B
unset COUNT  # 取消变量
ss="kkkkkk"
echo "value = $ss"


a=(1 2 3 4 5)
echo $a
echo ${a[*]}
echo ${#a[*]}   # 计算元素个数
echo ${a[2]}    # 取下标为2的元素
a[2]=9
echo ${a[2]}    # 取下标为2的元素
unset a[2]      # 删除第2个元素
unset a

# 位置变量
echo $0
echo $1


echo $PWD
val1=3
val2=4
temp=`expr $val1 + $val2`
echo $temp

val1="hello"
val2="hell"
test $val1 = $val2
echo $?

intere=1
intere2=2

if [$intere -eq $intere2]
then
    echo "exists"
else
    echo "no exists"
fi


a=(1 2 3 4 5)
for i in "${a[@]}"
do
    echo $i
done

for i in 1 2 3 4 5
do
    echo $i
done


function fun()
{
    echo "hello world"
    echo $1
    return 1;
}

fun linux
ret=$?
echo $ret