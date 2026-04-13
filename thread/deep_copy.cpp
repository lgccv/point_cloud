// 深拷贝
#include<iostream>
#include <glog/logging.h>

class Integer{
private:
    int* m_pi;

public:
    Integer(int i = 0){
        m_pi = new int(i);
    }

    void print(void){
        LOG(INFO) << "*m_pi:" << m_pi;
        LOG(INFO) << "*m_pi:" << *m_pi;
    }

    ~Integer(){
        LOG(INFO) <<"delete m_pi  " << "thread_id:" << pthread_self();
        delete m_pi;
    }

    // 深拷贝构造函数:否则浅拷贝就是原样复制
    Integer(const Integer &that)
    {
        m_pi = new int(*that.m_pi);
    }

    // 拷贝赋值函数
    Integer &operator=(const Integer &that){
        LOG(INFO) << "operator=";
        if (this != &that)
        {
            delete m_pi;
            m_pi = new int(*that.m_pi);
        }
        return *this;
    }

};

int main()
{
    Integer i1(100);

    Integer i2 = i1;

    i1.print();
    i2.print();

    // 如果没有拷贝赋值函数，这个是浅拷贝，函数又会报错
    Integer i3;
    i3 = i1;

    return 0;
}