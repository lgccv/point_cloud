#include"Eigen_helper.h"

EigenHelper::EigenHelper()
{
    transform = Eigen::Affine3f::Identity();

    rotation_matrix =
        (Eigen::AngleAxisf(0, Eigen::Vector3f::UnitX()) *
         Eigen::AngleAxisf(0, Eigen::Vector3f::UnitY()))
            .toRotationMatrix();

    transform.rotate(rotation_matrix);
    transform.translate(rotation_vec);

    transform = rotation_matrix * rotation_vec;  // 这是先平移后旋转

    plane_model = Eigen::Vector4f(0.0f, 0.0f, 1.0f,0.0f);
    plane_model[0] = 0;
    plane_model[1] = 1;
    plane_model[2] = 2;
    plane_model[3] = 3;

    q = Eigen::Quaternionf::Identity();
}


void EigenHelper::EulerToQuaternion(double yaw, double roll, double pitch, Eigen::Quaternionf &quaternion_) 
{
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);

    quaternion_.w() = cr * cp * cy + sr * sp * sy;
    quaternion_.x() = sr * cp * cy - cr * sp * sy;
    quaternion_.y() = cr * sp * cy + sr * cp * sy;
    quaternion_.z() = cr * cp * sy - sr * sp * cy;
}


void EigenHelper::QuaternionToEuler(const Eigen::Quaternionf &quat, Eigen::Vector3f &euler_angles) {
    // roll
    float sinr_cosp = 2 * (quat.w() * quat.x() + quat.y() * quat.z());
    float cosr_cosp = 1 - 2 * (quat.x() * quat.x() + quat.y() * quat.y());
    float roll = std::atan2(sinr_cosp, cosr_cosp);

    // pitch
    float sinp = 2 * (quat.w() * quat.y() - quat.z() * quat.x());
    float pitch = 0;
    if (std::abs(sinp) >= 1)
        pitch = std::copysign(M_PI / 2, sinp);  // use 90 degrees if out of range
    else
        pitch = std::asin(sinp);

    // yaw
    float siny_cosp = 2 * (quat.w() * quat.z() + quat.x() * quat.y());
    float cosy_cosp = 1 - 2 * (quat.y() * quat.y() + quat.z() * quat.z());

    float yaw = std::atan2(siny_cosp, cosy_cosp);

    euler_angles(0) = roll;
    euler_angles(1) = pitch;
    euler_angles(2) = yaw;
}

void EigenHelper::trans_point(Eigen::Affine3f& transform,Eigen::Vector3f input_point,Eigen::Vector3f& output_point)
{
    // 平移和旋转都包含的仿射变换矩阵
     output_point = transform * input_point;
}

void trans_point(Eigen::Matrix3f& transform,Eigen::Vector3f input_point,Eigen::Vector3f& output_point)
{
    // 只有旋转，不包含平移
    output_point = transform * input_point;
}

float EigenHelper::norm_of_vector3f(Eigen::Vector3f point)
{
    // 计算向量的模长,也就是两点的距离
    return point.norm();
}

void EigenHelper::print_vector3f(Eigen::Vector3f point)
{
    std::cout << point.x() << " ";
    std::cout << point.y() << " ";
    std::cout << point.z() << " ";
}

void EigenHelper::gen_matrix3f(float roll,float pitch)
{
    //得到3*3的矩阵
    rotation_matrix =(Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) *Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY())).toRotationMatrix();
}