#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <chrono>
#include <atomic>
#include <unistd.h>

// CPU密集型计算：计算质数
bool is_prime(uint64_t n) {
    if (n <= 1) return false;
    if (n <= 3) return true;
    if (n % 2 == 0 || n % 3 == 0) return false;
    
    for (uint64_t i = 5; i * i <= n; i += 6) {
        if (n % i == 0 || n % (i + 2) == 0)
            return false;
    }
    return true;
}

// 矩阵乘法运算
void matrix_multiply(int size) {
    std::vector<std::vector<double>> a(size, std::vector<double>(size, 1.5));
    std::vector<std::vector<double>> b(size, std::vector<double>(size, 2.5));
    std::vector<std::vector<double>> c(size, std::vector<double>(size, 0.0));
    
    for (int i = 0; i < size; i++) {
        for (int j = 0; j < size; j++) {
            for (int k = 0; k < size; k++) {
                c[i][j] += a[i][k] * b[k][j];
            }
        }
    }
}

// 复杂的数学运算
void complex_math_operations() {
    double result = 0.0;
    for (uint64_t i = 0; i < 10000000; i++) {
        result += std::sin(i) * std::cos(i) * std::tan(i / 1000.0 + 1.0);
        result += std::sqrt(i) * std::log(i + 1);
        result += std::exp(i / 10000000.0);
    }
}

// 工作线程函数
void worker_thread(int thread_id, std::atomic<bool>& running) {
    std::cout << "线程 " << thread_id << " 开始运行" << std::endl;
    
    uint64_t counter = 0;
    uint64_t prime_count = 0;
    
    while (running) {
        // 质数计算
        for (uint64_t i = counter; i < counter + 1000; i++) {
            if (is_prime(i)) {
                prime_count++;
            }
        }
        counter += 1000;
        
        // 矩阵运算
        if (counter % 10000 == 0) {
            matrix_multiply(100);
        }
        
        // 复杂数学运算
        if (counter % 5000 == 0) {
            complex_math_operations();
        }
        
        // 每100万次迭代打印一次信息
        if (counter % 1000000 == 0) {
            std::cout << "线程 " << thread_id << ": 已处理 " << counter 
                     << " 个数字, 找到 " << prime_count << " 个质数" << std::endl;
        }
    }
    
    std::cout << "线程 " << thread_id << " 停止运行" << std::endl;
}

int main() {
    std::cout << "=== CPU密集型测试程序 ===" << std::endl;
    std::cout << "此程序将创建多个线程进行高强度CPU计算" << std::endl;
    
    // 获取系统CPU核心数
    unsigned int num_threads = std::thread::hardware_concurrency();
    if (num_threads == 0) num_threads = 4;
    
    std::cout << "检测到 " << num_threads << " 个CPU核心" << std::endl;
    std::cout << "将创建 " << num_threads << " 个工作线程" << std::endl;
    std::cout << "程序将运行60秒后自动停止" << std::endl;
    std::cout << "\n使用方法：" << std::endl;
    std::cout << "1. 打开另一个终端，运行: htop" << std::endl;
    std::cout << "2. 或者运行: perf top -p $(pgrep cpu_intensive)" << std::endl;
    std::cout << "3. 或者运行: perf record -g -p $(pgrep cpu_intensive)" << std::endl;
    std::cout << "   然后用 Ctrl+C 停止记录，再运行: perf report" << std::endl;
    std::cout << "\n按回车键开始...\n" << std::endl;
    std::cin.get();
    
    std::atomic<bool> running(true);
    std::vector<std::thread> threads;
    
    // 创建工作线程
    for (unsigned int i = 0; i < num_threads; i++) {
        threads.emplace_back(worker_thread, i, std::ref(running));
    }
    
    std::cout << "\n所有线程已启动，开始高强度计算..." << std::endl;
    std::cout << "进程PID: " << getpid() << std::endl;
    
    // 运行60秒
    std::this_thread::sleep_for(std::chrono::seconds(60));
    
    std::cout << "\n正在停止所有线程..." << std::endl;
    running = false;
    
    // 等待所有线程结束
    for (auto& thread : threads) {
        thread.join();
    }
    
    std::cout << "\n程序已完成，所有线程已停止。" << std::endl;
    
    return 0;
}
