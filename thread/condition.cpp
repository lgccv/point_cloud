// 条件变量主要用于生产者和消费者问题
// 必要性：为了实现等待某个资源，让线程休眠，提高运行效率
// 如果使用死循环，效率较低
// 要和互斥量一起使用

#include <glog/logging.h>
#include <iostream>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <stdio.h>
#include <vector>

pthread_cond_t has_cond = PTHREAD_COND_INITIALIZER;
pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

std::vector<int> a;
void *product(void *arg)
{
    LOG(INFO) << "product";
    int i = 0;
    while (i < 10)
    {
        a.push_back(i);
        LOG(INFO) << "value:i:" << i;
        ++i;
        usleep(1000);
    }
    return nullptr;
}

void *product2(void *arg)
{
    LOG(INFO) << "product2";
    int i = 0;
    while (1) // 不停的生成
    {
        pthread_mutex_lock(&lock);
        a.push_back(i);
        LOG(INFO) << "push value:" << i;
        i = i+1;
        LOG(INFO) << "发送single" ;
        pthread_cond_signal(&has_cond);
        pthread_mutex_unlock(&lock);
        usleep(1000000);
    }
    return nullptr;
}

void *saler(void *arg)
{
    LOG(INFO) << "saler";
    while (1)
    {
        if (a.size() > 0)
        {
            LOG(INFO) << "id:" << pthread_self() << "value:" << a[0];
            a.erase(a.begin());
        }

    }
    return nullptr;
}

void *saler2(void *arg)
{
    LOG(INFO) << "saler";
    while (1)
    {
        pthread_mutex_lock(&lock);
        // 如果a是空的，就一直等待信号
        if (a.empty())
        {
            LOG(INFO) << "等待single" ;
            pthread_cond_wait(&has_cond, &lock);
            LOG(INFO) << "等待single finish" ;
        }
        LOG(INFO) << "id:" << pthread_self() << "value:" << a[0];
        a.erase(a.begin());
        pthread_mutex_unlock(&lock);
        usleep(1000000);
    }
    return nullptr;
}


int main()
{
    pthread_t tid1, tid2;

    // 生产者
    // pthread_create(&tid1, NULL, product2, NULL);
    // 消费者
    pthread_create(&tid2, NULL, saler2, NULL);
    usleep(1000);
    pthread_create(&tid1, NULL, product2, NULL);

    pthread_join(tid1,nullptr);
    pthread_join(tid2,nullptr);

    return 0;
}