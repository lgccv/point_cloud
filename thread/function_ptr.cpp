// 函数指针
#include <stdio.h>
#include <glog/logging.h>
#include <functional>

void print_hello()
{
    LOG(INFO) << "hello world";
}

typedef void (* pType)();

void print_hello_ptr(void (* p)())
{
    p();
    LOG(INFO) << "finish";
}

using Callback =  std::function<void()>;
void print_hello_ptr_callback(Callback p)
{
    p();
    LOG(INFO) << "finish";
}

int main()
{
    // pType p;
    // p = print_hello;
    // p();
    print_hello_ptr(print_hello);

    using Callback =  std::function<void()>;
    Callback cb = print_hello;
    print_hello_ptr_callback(cb);
    return 0;
}