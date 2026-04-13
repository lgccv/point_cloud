// log的用法
# include <glog/logging.h>
# include <Eigen/Dense>

int main()
{
    LOG(INFO) << "ok";
    Eigen::Vector3f a;
    return 0;
}