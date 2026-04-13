// 互斥锁的使用
#include <glog/logging.h>
#include <iostream>
#include <pthread.h>
#include <sched.h>

int i = 0;

class GMutex{
    public:
        pthread_mutex_t g_mutex = PTHREAD_MUTEX_INITIALIZER;
};

GMutex gmutex;

void *func(void *arg) {
    int id = *static_cast<int *>(arg);
    while (i < 20) {
        pthread_mutex_lock(&gmutex.g_mutex);
        LOG(INFO) <<"id:" << id << "i:" << i << ", tid:" << gettid();
        i++;
        pthread_mutex_unlock(&gmutex.g_mutex);
        usleep(1000);  // 延时交出控制权

    }
    return nullptr;
}

int main() {
    pthread_t tids[2];
    int ids[2] = {0, 1};

    pthread_create(&tids[0], nullptr, func, &ids[0]);
    pthread_create(&tids[1], nullptr, func, &ids[1]);

    // 阻塞当前线程，主线程等待子线程完成
    pthread_join(tids[0], nullptr);
    pthread_join(tids[1], nullptr);

    return 0;
}