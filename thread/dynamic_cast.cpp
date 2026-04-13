// 向上转化(派生类转基类)

#include <glog/logging.h>
#include <iostream>

class Base{
public:
    void f(){
        LOG(INFO) << "Base";
    }
};

class Derive:public Base{
public:
    void f(){
        LOG(INFO) << "deriverd f()";
    }
};
int main()
{
    // dynamic_case的两个要点：
    // 1、两个类之间是否有父子关系
    // 2、是否具有多态特性
    Base* pb = nullptr;

    Derive d;


    LOG(INFO) << "before pb:" << pb;
    pb = dynamic_cast<Base*>(&d); // 向上转换，派生类向基类转化
    if (pb)
    {
        LOG(INFO) << "dynamic_cast success";
    }
    else
    {
        LOG(INFO) << "dynamic_cast fail";
    }

    
    LOG(INFO) << "after pb:" << pb;

    LOG(INFO) << "typeid:" << typeid(pb).name();
    LOG(INFO) << "*typeid:" << typeid(*pb).name();
    pb->f();

    return 0;
}