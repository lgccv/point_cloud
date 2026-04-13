#include "vector_helper.h"
#include <vector>
#include <iostream>

VectorHelper::VectorHelper()
{
    // 预分配内存
    value.reserve(100); // 预分配100个元素的容量
}

void VectorHelper::create_vector()
{
    // 在创建 vector 容器时，也可以指定元素个数：
    value.resize(20);
}

void VectorHelper::append()
{
    // 在创建 vector 容器时，也可以指定元素个数：
    value.emplace_back(10);
    value.push_back(10);
}

void VectorHelper::pop()
{
    // 在创建 vector 容器时，也可以指定元素个数：
    value.pop_back();
}


void VectorHelper::len()
{
    value.size();
}

void VectorHelper::empty()
{
    value.empty();
}

void VectorHelper::resize()
{
    value.resize(8); // 大小改为8，新增元素默认初始化
}

void VectorHelper::forprint()
{ 
    for (auto it = value.begin(); it != value.end(); ++it) {
        std::cout << *it << " ";
    }

    for (auto& it : value)
    {
        std::cout << it << " ";
    }

}


