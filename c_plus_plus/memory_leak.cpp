#include <iostream>
#include <unistd.h>

// 内存泄漏程序：持续申请内存但不释放
int main() {
    std::cout << "内存泄漏程序开始运行..." << std::endl;
    std::cout << "按 Ctrl+C 停止程序" << std::endl;
    
    int leak_count = 0;
    
    // 无限循环，持续分配内存但不释放
    while (true) {
        // 每次分配 1MB 的内存
        char *ptr = new char[1024 * 1024];
        
        // 往内存里写入数据
        for (int i = 0; i < 1024 * 1024; i++) {
            ptr[i] = 'A';
        }
        
        leak_count++;
        
        // 每分配 10MB 打印一次信息
        if (leak_count % 10 == 0) {
            std::cout << "已泄漏内存: " << leak_count << " MB" << std::endl;
        }
        
        // 睡眠 100ms，让内存泄漏过程更容易观察
        usleep(100000);
    }
    
    return 0;
}
