// vector的用法
// 申请、判断是否为空、预留内存、push、传值、传引用


#include <vector>
#include <iostream>
#include <memory>
#include <chrono>
#include <cstdint>
#include <thread>

// 传值、传地址、传引用
void trans_value(std::vector<int> a_copy,std::vector<int>& b_copy,std::shared_ptr<std::vector<int>> c_copy,std::shared_ptr<std::vector<int>>& d_copy)
{
    std::cout << a_copy.size();
    std::cout << b_copy.size();
    std::cout << c_copy->size();
    std::cout << d_copy->size();

}


inline uint64_t getTimestampInMs() {
    return static_cast<uint64_t>(
               std::chrono::high_resolution_clock::now().time_since_epoch().count()) /
           1e6;
}

int main()
{

    std::cout << getTimestampInMs() << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::cout << getTimestampInMs() << std::endl;
    return 0;
    std::vector<int> a;
    std::cout << a.size()<< std::endl;
    std::cout << a.empty() << std::endl;

    a.push_back(2);
    std::cout << a.size()<< std::endl;
    a.clear();
    std::cout << a.size()<< std::endl;
    std::cout << a.empty() << std::endl;

    std::vector<int> b;
    // size还是0
    b.reserve(10);
    std::cout << b.size()<< std::endl;
    b.emplace_back(3);
    std::cout << b.size()<< std::endl;

    std::shared_ptr<std::vector<int>> c;
    // 可以用来判断是否初始化
    std::cout << c << std::endl;
    c = std::make_shared<std::vector<int>>();
    std::cout << "value:" << c << std::endl;
    c->reserve(10);
    std::cout << c->size()<< std::endl;
    c->emplace_back(3);
    std::cout << c->size()<< std::endl;


    // 如果是传值，不会影响原值
    // 如果传引用，会影响原值
    // 如果传指针
    // 函数接收指针的副本
// 可以修改指针指向的内容（*ptr = 值）
// 不能修改原指针本身（让调用者的指针指向其他地址）


    // 函数接收指针的引用
// 可以修改指针指向的内容
// 可以修改原指针本身（让调用者的指针指向其他地址


    trans_value(a,b,c,c);



    return 0;

}