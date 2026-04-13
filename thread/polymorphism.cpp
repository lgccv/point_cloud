// 多态
// 拿基类的指针，实际执行派生类的对象
#include <iostream>
#include <glog/logging.h>
#include <typeinfo>
class Shape
{
public:
    virtual void draw(void) = 0; // 纯虚函数,类也变成了抽象类，不能直接实例化

    virtual void cal_area(void)  // 虚函数：允许覆盖
    {
        LOG(INFO) << "draw shape";
    }

    // 虚析构函数可以帮助先执行子类的析构函数，再执行父类的析构函数，否则只执行父类的析构函数，不执行派生类的析构函数
};

class Rect:public Shape{
    public:
        void draw(void){
            LOG(INFO) << "draw rect";
        }
};

class Circle:public Shape{
    public:
        void draw(void){
            LOG(INFO) << "draw circle";
        }
};

class Ellipse:public Shape{
    public:
        void draw(void){
            LOG(INFO) << "draw ellipse";
        }
};


int main()
{
    Ellipse e;
    e.draw();
    int i= 5 ;


    LOG(INFO) << "typeid:" << typeid(e).name();  // 查看是什么类型

    LOG(INFO) << "typeid:" << typeid(int).name();
    // 调用父类的方法
    //e.Shape::draw();

    // 用基类的指针执行派生类的函数,实际执行的是字子类的执行覆盖版本，而不是基类中的原始版本，称为"多态"
    Shape* obj = &e;
    obj->draw();
    return 0;
}