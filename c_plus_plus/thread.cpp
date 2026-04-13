#include <iostream>
#include <glog/logging.h>
#include <pthread.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <thread>


// 查看线程  ps -eLf | grep thread_test

void* testThread(void *arg)
{
    LOG(INFO) << "thread_id:" << pthread_self();
    // 退出线程
    sleep(5);
    //pthread_exit((void*)"thread exit");
    LOG(INFO) << "last thread_id:" << pthread_self();
    return NULL;
}

int main()
{
    // std::thread t;
    // t.

    // pthread_t tid;
    // int ret;
    // int arg =5;
    // // 如果主线程退出，子线程自动退出
    // // 通过地址传递参数，注意类型的转换
    // ///*******///
    // // ret = pthread_create(&tid, NULL, testThread, (void*)&arg);  // 首先取变量的地址，然后将地址转为(void *)类型
    // /// LOG(INFO) << *(int*)arg;    // 首先将地址转为(int *)的地址，然后用* 取值
    // ///*******///
    // ret = pthread_create(&tid, NULL, testThread, NULL);
    // LOG(INFO) << "tid:" << tid;

    // // void* result;
    // // 因为线程结束，并不会主动释放资源
    // // // pthread_join 是阻塞函数，如果线程没有结束，则一直等待；
    // // pthread_join(tid,&result);

    // // 将线程与主线程切断联系,当线程结束时，会主动释放资源
    // pthread_detach(tid);

    // //LOG(INFO) << "pthread_join result:" << (char*)result;

    // LOG(INFO) << "main thread end \n";
    // // LOG(INFO) << "main thread:" <<syscall(SYS_gettid);
    // // sleep(1);
    // return 0;

    std::thread t();

    t.joi

}