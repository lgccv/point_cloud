#include <iostream>
#include <glog/logging.h>


template  <typename T>
class Person{
public:
    T m_age;

    Person(T age):m_age(age){}

public:
    T print();
};

template  <typename T>
T Person<T>::print(){
    return m_age;
}




int main()
{
    Person<int> person(10.3);
    LOG(INFO) << person.print();

    Person<double>* obj = new Person<double>(12.3);
    LOG(INFO) << obj->print();
    return 0;
}