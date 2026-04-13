#ifndef VECTORHELPER
#define VECTORHELPER
# include <vector>
# include <Eigen/Dense>

class VectorHelper
{
    public:
        VectorHelper();
        ~VectorHelper();

    public:
        void create_vector();
        void append();
        void pop();
        void len();
        void resize();
        void forprint();
        void reverse();
        void empty();

    public:
        std::vector<int> value;

};

#endif