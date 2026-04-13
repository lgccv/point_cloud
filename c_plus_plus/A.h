#pragma once
# include <iostream>
class A
{
public:
    static A* instance()
    {
        if (m_instance ==NULL)
        {
            m_instance = new A();
        }
        return m_instance;
    }

    void show()
    {
        std::cout<< m_name << std::endl;

    }


private:
    A():m_name("A"){};
    A(const A&);
    ~A(){}
    A & operator = (const A &);
    
private:
    string m_name;
    static A* m_instance;

};

A* A::m_instance = NULL;