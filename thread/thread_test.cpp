#include <glog/logging.h>
#include <pthread.h>
#include <unistd.h>

class Cthread{
public:
    void print()
    {
        LOG(INFO) << "thread_id:" << pthread_self() << "value m:" <<m << "addr:" << &m;
        m = m +1; 
    }

    Cthread(int arg):m(arg){}

public:
    int m;

};

static void* run_print(void* arg)
{
    auto* obj = static_cast<Cthread*>(arg);
    while (obj->m < 30)
    {
        obj->print();
        usleep(1000);
    }
    return nullptr;
}



int main()
{
    Cthread c1(10),c2(20);
    pthread_t t1, t2;
    pthread_create(&t1, nullptr, run_print, &c1);
    pthread_create(&t2, nullptr, run_print, &c2);
    pthread_join(t1, nullptr);
    pthread_join(t2, nullptr);

    return 0;
}