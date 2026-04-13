// 静态成员变量：类之间共享数据
// 单例模式
// 静态成员函数只能访问静态成员变量
#include<glog/logging.h>
#include <iostream>

class Signleton{
private:
    int m_i;

private:
    // 构造函数设为private
    Signleton(int i=0){
        m_i= 0;
    }

private:
    // 静态成员变量
    static Signleton m_instance;


public:
    // 静态成员函数，返回引用克直接操作唯一实例
    static Signleton& getInstance()
    {
        return m_instance;
    }

    void print()
    {
        LOG(INFO) << "m_i:" << m_i;
    }
};

// 给静态成员变量赋值
Signleton Signleton::m_instance = 111;

int main()
{
    Signleton& s1 = Signleton::getInstance();
    Signleton& s2 = Signleton::getInstance();
    Signleton& s3 = Signleton::getInstance();

    // 输出的地址都是一样的，所以是同一个对象
    LOG(INFO) << "s1:" << &s1;
    s1.print();
    LOG(INFO) << "s2:" << &s2;
    LOG(INFO) << "s3:" << &s3;
    
    return 0;
}