#include<glog/logging.h>

// int add(int a,int b)
// {
//     return a+b;
// }

// double dd(double a,double b)
// {
//     return a+b;
// }

template <typename t1,typename t2>
t2 add(t1 a,t2 b)
{
    return a+b;
}

template <typename t1>
t1 add(t1 a,t1 b)
{
    return a+b;
}

// 让代码和逻辑相关，和数据类型不相关
int main()
{
    LOG(INFO)<< "int add:" << add(9,3);

    LOG(INFO)<< "float add:" << add(1.2,3.3);

    LOG(INFO)<< "float add:" << add(9,3.3);

    LOG(INFO)<< "float add:" << add<int>(9,3.3); // 显示指定模版参数类型

    return 0;
}