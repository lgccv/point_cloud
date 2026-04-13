//sudo apt install libeigen3-dev
//find_package(Eigen3 REQUIRED)
//include_directories(${EIGEN3_INCLUDE_DIR})
//include <Eigen/Dense>
# ifndef EIGENHELPER
# define EIGENHELPER
# include <iostream>
# include <Eigen/Dense>

class EigenHelper
{
    public:
        EigenHelper();
        ~EigenHelper();

    public:
        //旋转向量、旋转矩阵、四元数
        void EulerToQuaternion(double yaw, double roll, double pitch, Eigen::Quaternionf &quaternion_);
        void QuaternionToEuler(const Eigen::Quaternionf &quat, Eigen::Vector3f &euler_angles);
        void trans_point(Eigen::Affine3f& transform,Eigen::Vector3f input_point,Eigen::Vector3f& output_point);
        void trans_point(Eigen::Matrix3f& transform,Eigen::Vector3f input_point,Eigen::Vector3f& output_point);
        float norm_of_vector3f(Eigen::Vector3f point);
        void print_vector3f(Eigen::Vector3f point);
        void gen_matrix3f(float roll,float pitch);

    public:
        Eigen::Matrix3f rotation_matrix;  // 旋转矩阵(3*3)
        Eigen::Affine3f transform;        // 变换矩阵(4*4),更通用，包含了缩放
        Eigen::Vector3d rotation_vec;     // 平移向量(3*1)，表示一个点
        Eigen::Vector4f plane_model;      // 表示一个平面
        Eigen::Quaterniond quaterniond;   // 四元数(4*1)
        Eigen::AngleAxisd angle_axisd;    // 旋转向量(3*1)
        Eigen::Isometry3d isometry3d;     // 变换矩阵(4*4)
        Eigen::Quaternionf q;
};

# endif