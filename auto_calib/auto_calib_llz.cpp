#include <glog/logging.h>
#include <Eigen/Dense>
#include <iostream>
#include <limits>
#include <iomanip>
#include <cmath>
#include "pcl_helper.h"
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/common/transforms.h>

// 平面拟合结果结构体
struct PlaneEstimate {
    float a, b, c, d;  // 平面方程系数: ax + by + cz + d = 0
    float rmse;        // 均方根误差
    float mean_error;  // 平均误差
    float max_error;   // 最大误差
    float min_error;   // 最小误差
    int point_count;   // 点云数量
};

// 计算点到平面的距离
float pointToPlaneDistance(const pcl::PointXYZ& point, float a, float b, float c, float d) {
    return std::abs(a * point.x + b * point.y + c * point.z + d) / std::sqrt(a*a + b*b + c*c);
}

// 拟合平面并计算误差指标
PlaneEstimate fitPlaneAndCalcError(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud) {
    PlaneEstimate result = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    
    if (cloud->points.empty()) {
        return result;
    }
    
    // RANSAC平面拟合
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);  // 使用普通平面模型
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(500);
    seg.setDistanceThreshold(0.01);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);
    
    if (coefficients->values.size() < 4 || inliers->indices.empty()) {
        return result;
    }
    
    // 获取平面系数
    result.a = coefficients->values[0];
    result.b = coefficients->values[1];
    result.c = coefficients->values[2];
    result.d = coefficients->values[3];
    result.point_count = cloud->points.size();
    
    // 标准化法向量使c为正
    if (result.c < 0) {
        result.a = -result.a;
        result.b = -result.b;
        result.c = -result.c;
        result.d = -result.d;
    }
    
    // 计算所有点的误差
    float sum_squared_error = 0;
    float sum_error = 0;
    result.max_error = 0;
    result.min_error = std::numeric_limits<float>::max();
    
    for (const auto& pt : cloud->points) {
        float dist = pointToPlaneDistance(pt, result.a, result.b, result.c, result.d);
        sum_squared_error += dist * dist;
        sum_error += dist;
        result.max_error = std::max(result.max_error, dist);
        result.min_error = std::min(result.min_error, dist);
    }
    
    result.rmse = std::sqrt(sum_squared_error / result.point_count);
    result.mean_error = sum_error / result.point_count;
    
    return result;
}

// 根据平面法向量构建矫正到水平的变换
Eigen::Affine3f buildLevelingTransform(const PlaneEstimate& plane) {
    Eigen::Vector3f n(plane.a, plane.b, plane.c);
    float norm = n.norm();
    if (norm < 1e-6f) {
        return Eigen::Affine3f::Identity();
    }
    n /= norm;
    float d_norm = plane.d / norm;

    Eigen::Quaternionf q = Eigen::Quaternionf::FromTwoVectors(n, Eigen::Vector3f::UnitZ());
    Eigen::Affine3f tf = Eigen::Affine3f::Identity();
    tf.linear() = q.toRotationMatrix();
    tf.translation() = Eigen::Vector3f(0.0f, 0.0f, d_norm);
    return tf;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();;
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori_translate = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();;


template <class Quaternion>
static void EulerToQuaternion(double yaw, double roll, double pitch, Quaternion &quaternion_) {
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

template <class Quaternion>
static void QuaternionToEuler(const Quaternion &quaternion, double &yaw, double &roll,
                              double &pitch) {
    auto w = quaternion.w();
    auto x = quaternion.x();
    auto y = quaternion.y();
    auto z = quaternion.z();
    //    yaw = atan2(2*(w * z + x * y), 1 - 2 * (z * z + x * x));
    //    roll = asin(2*(w * x - y * z));
    //    pitch = atan2(w * y + z * x, 1 - 2 * (x * x + y * y));
    double sinr_cosp = 2 * (w * x + y * z);
    double cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = 2 * (w * y - z * x);
    if (std::abs(sinp) >= 1)
        pitch = std::copysign(M_PI / 2, sinp);  // use 90 degrees if out of range
    else
        pitch = std::asin(sinp);

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (w * z + x * y);
    double cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}


int main()
{
    // 将点云移回原点，取9块区域进行标定
    PclHelper m_helper;
    m_helper.LoadPLY("/home/standard/桌面/新建文件夹/cloud_downsampled_calib.ply",point_cloud);
    // ========== 测试：生成已知参数的平面点云并验证拟合结果 ==========
    std::cout << "\n====== 测试：生成已知平面并验证拟合 ======\n" << std::endl;

    // Eigen::Quaternionf quat;
    // EulerToQuaternion(0.0, 0.0,90*M_PI/180, quat);
    // Eigen::Matrix3f calibration_matrix_f = quat.matrix();

    // Eigen::Quaternionf rotate_;
    // rotate_ = Eigen::Quaternionf(calibration_matrix_f);
    // double yaw,roll,pitch;
    // QuaternionToEuler(rotate_, yaw, roll, pitch);
    // LOG(INFO) << "yaw:" << yaw*180/M_PI << "roll:" << roll*180/M_PI << "pitch:" << pitch*180/M_PI;

    // Eigen::Vector3f world_point = quat * Eigen::Vector3f(1,0,0);

    // LOG(INFO) << "world_point:" << world_point;
    // return 0;

    // 设定已知参数
    float test_roll = 30.0f * M_PI / 180.0f;    // 30度
    float test_pitch = 30.0f * M_PI / 180.0f;   // 30度
    float test_height = -0.5f;                  // -0.5m
    
    std::cout << "输入参数:" << std::endl;
    std::cout << "  roll: " << test_roll * 180.0f / M_PI << " 度" << std::endl;
    std::cout << "  pitch: " << test_pitch * 180.0f / M_PI << " 度" << std::endl;
    std::cout << "  height: " << test_height << " m" << std::endl;
    
    // 生成水平平面点云（在xy平面上，范围[-0.5, 0.5] x [-0.5, 0.5]）
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_plane = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for (float x = -0.5f; x <= 0.5f; x += 0.01f) {
        for (float y = -0.5f; y <= 0.5f; y += 0.01f) {
            test_plane->points.push_back(pcl::PointXYZ(x, y, 0.0f));
        }
    }
    test_plane->width = test_plane->points.size();
    test_plane->height = 1;
    test_plane->is_dense = true;
    std::cout << "生成点云数量: " << test_plane->points.size() << std::endl;
    
    // 构建变换：先绕X轴旋转30度，再绕Y轴旋转30,再平移test_height
    Eigen::Affine3f test_transform = Eigen::Affine3f::Identity();

    test_transform.rotate(Eigen::AngleAxisf(test_roll, Eigen::Vector3f::UnitX()));   // 绕X轴旋转roll
    test_transform.rotate(Eigen::AngleAxisf(test_pitch, Eigen::Vector3f::UnitY()));  // 绕Y轴旋转pitch
    test_transform.translation() = Eigen::Vector3f(0.0f, 0.0f, test_height);         // Z方向平移

    // 应用变换
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_plane_transformed = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::transformPointCloud(*test_plane, *test_plane_transformed, test_transform);
    std::cout << "变换后点云数量: " << test_plane_transformed->points.size() << std::endl;
    m_helper.cloud_viewer_simple(test_plane_transformed);


    // 通过拟合平面得到数据
    std::cout << "开始拟合平面..." << std::endl;
    PlaneEstimate test_fit = fitPlaneAndCalcError(test_plane_transformed);
    std::cout << "拟合完成, a=" << test_fit.a << " b=" << test_fit.b << " c=" << test_fit.c << " d=" << test_fit.d << std::endl;
    
    if (std::abs(test_fit.c) < 1e-6) {
        std::cout << "错误: c值接近0，无法计算角度" << std::endl;
        return 1;
    }
    
    // 正向变换是 Rx(roll) * Ry(pitch)，法向量变换后：
    // n' = (sin(pitch), -sin(roll)*cos(pitch), cos(roll)*cos(pitch))
    // 所以：a = sin(pitch), b = -sin(roll)*cos(pitch), c = cos(roll)*cos(pitch)
    float fitted_pitch = std::asin(test_fit.a);  // a = sin(pitch)
    float fitted_roll = std::atan2(-test_fit.b, test_fit.c);  // -b/c = tan(roll)
    float fitted_height = -test_fit.d / test_fit.c;

    LOG(INFO) << "fitted_pitch:" << fitted_pitch << ":deg:pitch" << fitted_pitch*180/M_PI;
    LOG(INFO) << "fitted_roll:" << fitted_roll<< ":deg:roll" << fitted_roll*180/M_PI;
    LOG(INFO) << "fitted_height:" << fitted_height;

    LOG(INFO) << "test_pitch:" << test_pitch;
    LOG(INFO) << "test_roll:" << test_roll;
    LOG(INFO) << "test_height:" << test_height;

    // 反向变换：正向是 p' = Rx(roll) * Ry(pitch) * p + (0,0,height)
    // 逆向是 p = Ry(-pitch) * Rx(-roll) * (p' - (0,0,height))
    //        = Ry(-pitch) * Rx(-roll) * p' + Ry(-pitch) * Rx(-roll) * (0,0,-height)
    Eigen::Matrix3f R_inv = Eigen::AngleAxisf(-fitted_pitch, Eigen::Vector3f::UnitY()).matrix() *
                            Eigen::AngleAxisf(-fitted_roll, Eigen::Vector3f::UnitX()).matrix();
    Eigen::Affine3f test_transform5 = Eigen::Affine3f::Identity();
    test_transform5.linear() = R_inv;
    test_transform5.translation() = R_inv * Eigen::Vector3f(0.0f, 0.0f, -fitted_height);
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_plane_transformed5 = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::transformPointCloud(*test_plane_transformed, *test_plane_transformed5, test_transform5);
    
    // 验证恢复后的点云Z坐标
    float min_z = 1e9, max_z = -1e9, avg_z = 0;
    for (const auto& pt : test_plane_transformed5->points) {
        min_z = std::min(min_z, pt.z);
        max_z = std::max(max_z, pt.z);
        avg_z += pt.z;
    }
    avg_z /= test_plane_transformed5->points.size();
    LOG(INFO) << "恢复后Z范围: [" << min_z << ", " << max_z << "], 平均: " << avg_z;
    
    m_helper.cloud_multi_viewer(test_plane_transformed5, test_plane);
    return 0;
}