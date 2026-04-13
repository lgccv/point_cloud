#include <iostream>
#include "add.h"
#include "sub.h"


int main()
{
    std::cout << "start" << std::endl;

    std::cout<< add(3,5) << std::endl;

    std::cout<< sub(5,3) << std::endl;

    std::cout << "end" << std::endl;

    return 0;
}