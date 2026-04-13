#include <glog/logging.h>
#include <Eigen/Dense>
#include <iostream>
#include <limits>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include "pcl_helper.h"
#include <pcl/segmentation/sac_segmentation.h>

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
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(500);
    seg.setDistanceThreshold(0.1);
    seg.setAxis(Eigen::Vector3f::UnitZ());
    seg.setEpsAngle(60.0f * M_PI / 180.0f);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);
    
    if (coefficients->values.size() < 4 || inliers->indices.empty()) {
        return result;
    }
    
    // 用RANSAC内点做一次最小二乘精修（PCA），提升参数精度与稳定性
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    for (int idx : inliers->indices) {
        const auto& pt = cloud->points[idx];
        centroid += Eigen::Vector3f(pt.x, pt.y, pt.z);
    }
    centroid /= static_cast<float>(inliers->indices.size());

    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (int idx : inliers->indices) {
        const auto& pt = cloud->points[idx];
        Eigen::Vector3f p(pt.x, pt.y, pt.z);
        Eigen::Vector3f diff = p - centroid;
        cov += diff * diff.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig(cov);
    Eigen::Vector3f n = eig.eigenvectors().col(0).normalized();

    result.a = n.x();
    result.b = n.y();
    result.c = n.z();
    result.d = -n.dot(centroid);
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


// template <class Quaternion>
// static void EulerToQuaternion(double yaw, double roll, double pitch, Quaternion &quaternion_) {
//     double cy = cos(yaw * 0.5);
//     double sy = sin(yaw * 0.5);
//     double cp = cos(pitch * 0.5);
//     double sp = sin(pitch * 0.5);
//     double cr = cos(roll * 0.5);
//     double sr = sin(roll * 0.5);

//     quaternion_.w() = cr * cp * cy + sr * sp * sy;
//     quaternion_.x() = sr * cp * cy - cr * sp * sy;
//     quaternion_.y() = cr * sp * cy + sr * cp * sy;
//     quaternion_.z() = cr * cp * sy - sr * sp * cy;
// }

// template <class Quaternion>
// static void QuaternionToEuler(const Quaternion &quaternion, double &yaw, double &roll,
//                               double &pitch) {
//     auto w = quaternion.w();
//     auto x = quaternion.x();
//     auto y = quaternion.y();
//     auto z = quaternion.z();
//     //    yaw = atan2(2*(w * z + x * y), 1 - 2 * (z * z + x * x));
//     //    roll = asin(2*(w * x - y * z));
//     //    pitch = atan2(w * y + z * x, 1 - 2 * (x * x + y * y));
//     double sinr_cosp = 2 * (w * x + y * z);
//     double cosr_cosp = 1 - 2 * (x * x + y * y);
//     roll = std::atan2(sinr_cosp, cosr_cosp);

//     // pitch (y-axis rotation)
//     double sinp = 2 * (w * y - z * x);
//     if (std::abs(sinp) >= 1)
//         pitch = std::copysign(M_PI / 2, sinp);  // use 90 degrees if out of range
//     else
//         pitch = std::asin(sinp);

//     // yaw (z-axis rotation)
//     double siny_cosp = 2 * (w * z + x * y);
//     double cosy_cosp = 1 - 2 * (y * y + z * z);
//     yaw = std::atan2(siny_cosp, cosy_cosp);
// }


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
    
    // 构建变换：先绕X轴旋转30度，再绕Y轴旋转30,再平移test_height
    Eigen::Affine3f test_transform = Eigen::Affine3f::Identity();

    test_transform.rotate(Eigen::AngleAxisf(test_roll, Eigen::Vector3f::UnitX()));   // 绕X轴旋转roll
    test_transform.rotate(Eigen::AngleAxisf(test_pitch, Eigen::Vector3f::UnitY()));  // 绕Y轴旋转pitch
    test_transform.translation() = Eigen::Vector3f(0.0f, 0.0f, test_height);         // Z方向平移

    // 应用变换
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_plane_transformed = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::transformPointCloud(*test_plane, *test_plane_transformed, test_transform);
    m_helper.cloud_viewer_simple(test_plane_transformed);


    // 通过拟合平面得到数据
    PlaneEstimate test_fit = fitPlaneAndCalcError(test_plane_transformed);
    Eigen::Vector3f n_fit(test_fit.a, test_fit.b, test_fit.c);
    LOG(INFO) << "n_fit1:" << n_fit[0] << ";" << n_fit[1] << ";" << n_fit[2];
    float n_norm = n_fit.norm();
    LOG(INFO) << "n_norm:" << n_norm;
    if (n_norm > 1e-6f) {
        n_fit /= n_norm;
        LOG(INFO) << "enter";
    }
    LOG(INFO) << "n_fit2:" << n_fit[0] << ";" << n_fit[1] << ";" << n_fit[2];

    // 当前构造顺序为 R = Rx(roll) * Ry(pitch)
    // n = R * [0,0,1]^T = [sin(pitch), -sin(roll)cos(pitch), cos(roll)cos(pitch)]
    float fitted_pitch = std::asin(std::max(-1.0f, std::min(1.0f, n_fit.x())));
    float fitted_roll = std::atan2(-n_fit.y(), n_fit.z());
    float fitted_height = -test_fit.d / test_fit.c;

    LOG(INFO) << "fitted_pitch:" << fitted_pitch << ":deg:pitch" << fitted_pitch*180/M_PI;
    LOG(INFO) << "fitted_roll:" << fitted_roll<< ":deg:roll" << fitted_roll*180/M_PI;
    LOG(INFO) << "fitted_height:" << fitted_height;

    float fitted_pitch2 = std::atan2(-test_fit.a, test_fit.c);
    float fitted_roll2 = std::atan2(test_fit.b, test_fit.c);
    float fitted_height2 = -test_fit.d / test_fit.c;

    LOG(INFO) << "fitted_pitch2:" << fitted_pitch2 << ":deg:pitch2" << fitted_pitch2*180/M_PI;
    LOG(INFO) << "fitted_roll2:" << fitted_roll2<< ":deg:roll2" << fitted_roll2*180/M_PI;
    LOG(INFO) << "fitted_height2:" << fitted_height2;

    LOG(INFO) << "test_pitch:" << test_pitch;
    LOG(INFO) << "test_roll:" << test_roll;
    LOG(INFO) << "test_height:" << test_height;

    // 用拟合结果重建正向变换，再取逆作为矫正变换，避免手写顺序/符号出错
    // Eigen::Affine3f estimated_forward = Eigen::Affine3f::Identity();
    // estimated_forward.rotate(Eigen::AngleAxisf(fitted_roll, Eigen::Vector3f::UnitX()));
    // estimated_forward.rotate(Eigen::AngleAxisf(fitted_pitch, Eigen::Vector3f::UnitY()));
    // estimated_forward.translation() = Eigen::Vector3f(0.0f, 0.0f, fitted_height);
    // Eigen::Affine3f test_transform5 = estimated_forward.inverse();
    // pcl::PointCloud<pcl::PointXYZ>::Ptr test_plane_transformed5 = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    // pcl::transformPointCloud(*test_plane_transformed, *test_plane_transformed5, test_transform5);
    // m_helper.cloud_multi_viewer(test_plane_transformed5, test_plane);

    Eigen::Affine3f test_transform5 = 
    Eigen::Affine3f(Eigen::AngleAxisf(-fitted_pitch, Eigen::Vector3f::UnitY())) * 
    Eigen::Affine3f(Eigen::AngleAxisf(-fitted_roll, Eigen::Vector3f::UnitX())) * 
    Eigen::Affine3f(Eigen::Translation3f(0.0f, 0.0f, -fitted_height));
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_plane_transformed5 = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::transformPointCloud(*test_plane_transformed, *test_plane_transformed5, test_transform5);
    m_helper.cloud_multi_viewer(test_plane_transformed5, test_plane);
    return 0;
}