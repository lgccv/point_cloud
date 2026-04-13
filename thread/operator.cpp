#include<glog/logging.h>
#include <iostream>


class Person{
public:
    int m_age = 10;

    // 重载<<
    friend std::ostream& operator<<(std::ostream& out,const Person& c)
    {
        out << "operator age:" << c.m_age;
        return out;

    }
};

int main()
{
    Person person;
    LOG(INFO) << "age:" << person.m_age;

    LOG(INFO) << "person:" << person;  // 相当于operator<<(cout,person)

    return 0;
}