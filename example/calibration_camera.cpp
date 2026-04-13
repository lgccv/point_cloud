// 相机标定
// 1、从相机坐标转换为相机地面坐标系 先R后P再Z
// 2、矫正平面，将相机地面坐标系矫正至绝对水平
// 3、从绝对水平面转换到车体坐标系 (先yaw 后 XY)

#include <glog/logging.h>
#include <Eigen/Dense>
#include <iostream>
#include <limits>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include "pcl_helper.h"
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/transforms.h>
#include <pcl/common/centroid.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>

struct PlaneInfo {
    std::vector<Eigen::Vector3f> points;
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    Eigen::Vector3f norm = Eigen::Vector3f::UnitZ();
};

// 用 PCA 计算平面中心和法向量
bool computePlaneNormal(PlaneInfo& plane_info)
{
    if (plane_info.points.size() < 3) {
        return false;
    }
    plane_info.center.setZero();
    for (const auto& p : plane_info.points) {
        plane_info.center += p;
    }
    plane_info.center /= static_cast<float>(plane_info.points.size()); // 计算这组点云的质心
    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();   // 定义一个3*3的矩阵
    for (const auto& p : plane_info.points) {
        Eigen::Vector3f d = p - plane_info.center;
        cov += d * d.transpose();
    }
    cov /= static_cast<float>(plane_info.points.size());  // 得到平均协方差矩阵
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(cov);  // 做特征值分解
    if (solver.info() != Eigen::Success) {
        return false;
    }
    // 最小特征值对应的特征向量就是平面法向量
    plane_info.norm = solver.eigenvectors().col(0).normalized();   //得到平面的法向量
    // 统一法向量朝上
    if (plane_info.norm.z() < 0.0f) {
        plane_info.norm = -plane_info.norm;
    }
    return true;
}

// 迭代优化平面点
bool iterationOptimalPlane(PlaneInfo& plane_info)
{
    if (plane_info.points.size() < 3) {
        return false;
    }
    const float dis_thresh = 1e-2f;
    const int max_iteration = 5;
    std::vector<Eigen::Vector3f> origin_points = plane_info.points;
    for (int i = 0; i < max_iteration; ++i) {
        if (!computePlaneNormal(plane_info)) { // 根据当前plane_info.points  重新计算这个平面的参数
            return false;
        }
        std::vector<Eigen::Vector3f> refined_points; // 存放本轮筛选后保留下的点
        refined_points.reserve(origin_points.size());
        for (const auto& pt : origin_points) {
            Eigen::Vector3f node = pt - plane_info.center;  // 计算当前点相对于平面中心的向量
            float dis = std::fabs(node.dot(plane_info.norm));   // 计算点到当前平面的法向距离
            if (dis < dis_thresh) {                             // 如果距离小于阈值0.01,认为这个点足够贴近平面
                refined_points.emplace_back(pt);                // 把这个带你加入本轮保留点集
            }
        }
        if (refined_points.size() < 3) {
            return false;
        }
        plane_info.points.swap(refined_points);    // 用这一轮筛选得到的更干净点集替换原来的 plane_info.points
        if (plane_info.points.size() / float(origin_points.size()) >= 0.95f) { // 如果当前保留下的点已经达到原始点数的95%以上，说明这一批点就很像一个平面，没必要继续迭代
            break;
        }
    }
    return computePlaneNormal(plane_info);   // 用最终筛选的点集重新计算一次平面参数
}

// @brief 
// 光学坐标转化为右手坐标
// 新 x = 原 z
// 新 y = 原 x
// 新 z = -原 y
// @return 
void optical_convert_right_hand_by_pcl(
    pcl::PointCloud<pcl::PointXYZ>::Ptr& origin_cloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& origin_cloud_right_hand)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform(0, 0) = 0.0f;  transform(0, 1) = 0.0f;  transform(0, 2) = 1.0f;
    transform(1, 0) = 1.0f;  transform(1, 1) = 0.0f;  transform(1, 2) = 0.0f;
    transform(2, 0) = 0.0f;  transform(2, 1) = -1.0f; transform(2, 2) = 0.0f;
    pcl::transformPointCloud(*origin_cloud, *origin_cloud_right_hand, transform);
}

void optical_convert_right_hand_by_for(
    pcl::PointCloud<pcl::PointXYZ>::Ptr origin_cloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& origin_cloud_right_hand)
{
    origin_cloud_right_hand->points.clear();
    origin_cloud_right_hand->points.reserve(origin_cloud->size());
    for (const auto& pt : origin_cloud->points)
    {
        pcl::PointXYZ new_pt;
        new_pt.x = pt.z;
        new_pt.y = pt.x;
        new_pt.z = -pt.y;
        origin_cloud_right_hand->points.push_back(new_pt);
    }
    origin_cloud_right_hand->width = origin_cloud_right_hand->size();
    origin_cloud_right_hand->height = 1;
    origin_cloud_right_hand->is_dense = origin_cloud->is_dense;
}



// PCL 版本: 右手坐标 -> 相机地面坐标系
// 顺序: 先 roll(X) -> 再 pitch(Y) -> 再 z 平移
void right_hand_to_camera_ground_by_pcl(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& origin_cloud_right_hand,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& camera_ground_cloud,
    float roll,
    float pitch,
    float install_z)
{
    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    transform.linear() =
        (Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
         Eigen::AngleAxisf(roll,  Eigen::Vector3f::UnitX()))
            .toRotationMatrix();
    transform.translation() = Eigen::Vector3f(0.0f, 0.0f, install_z);
    pcl::transformPointCloud(*origin_cloud_right_hand, *camera_ground_cloud, transform);
}

void right_hand_to_camera_ground_by_for(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& origin_cloud_right_hand,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& camera_ground_cloud,
    float roll,
    float pitch,
    float install_z)
{
    camera_ground_cloud->clear();
    camera_ground_cloud->reserve(origin_cloud_right_hand->size());
    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    Eigen::Quaternionf q;
    EulerToQuaternion(0.0, roll, pitch, q);
    transform.linear() = q.toRotationMatrix();  // 旋转顺序是Roll、pitch、Yaw
    transform.translation() = Eigen::Vector3f(0.0f, 0.0f, install_z);
    for (const auto& pt : origin_cloud_right_hand->points)
    {
        Eigen::Vector3f pt_raw(pt.x, pt.y, pt.z);
        Eigen::Vector3f pt_levelled = transform * pt_raw;
        pcl::PointXYZ new_pt;
        new_pt.x = pt_levelled.x();
        new_pt.y = pt_levelled.y();
        new_pt.z = pt_levelled.z();
        camera_ground_cloud->push_back(new_pt);
    }
    camera_ground_cloud->width = camera_ground_cloud->size();
    camera_ground_cloud->height = 1;
    camera_ground_cloud->is_dense = origin_cloud_right_hand->is_dense;
}

// 用裁剪出的地面平面做标定：
// 1. 拟合平面 ax + by + cz + d = 0
// 2. 把平面法向量旋到 +Z
// 3. 再沿 Z 平移，让平面落到 Z=0
void level_plane_to_z0_by_pcl_two_cal(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& plane_cloud,          // 用来拟合平面的局部区域，比如 filter_ground_cloud
    Eigen::Vector4f& plane_model_out,                                // 输出平面模型
    Eigen::Affine3f& final_transform_out)                            // 输出最终变换
{
    // 1) RANSAC 拟合平面
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(2000);
    seg.setDistanceThreshold(0.02f);
    seg.setInputCloud(plane_cloud);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    seg.segment(*inliers, *coefficients);
    if (inliers->indices.empty()) {
        std::cerr << "plane fitting failed." << std::endl;
        return;
    }
    float a = coefficients->values[0];
    float b = coefficients->values[1];
    float c = coefficients->values[2];
    float d = coefficients->values[3];
    Eigen::Vector3f normal(a, b, c);
    normal.normalize();
    // 保证法向量朝上
    if (normal.z() < 0.0f) {
        normal = -normal;
        d = -d;
    }
    plane_model_out << normal.x(), normal.y(), normal.z(), d;
    // 2) 提取平面内点，算一个平面中心点
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane_inliers(new pcl::PointCloud<pcl::PointXYZ>);
    extract.setInputCloud(plane_cloud);
    extract.setIndices(inliers);
    extract.setNegative(false);
    extract.filter(*plane_inliers);
    Eigen::Vector4f centroid4;
    pcl::compute3DCentroid(*plane_inliers, centroid4);
    Eigen::Vector3f plane_centroid = centroid4.head<3>();
    // 3) 构造旋转：把法向量对齐到 Z 轴
    Eigen::Quaternionf q = Eigen::Quaternionf::FromTwoVectors(normal, Eigen::Vector3f::UnitZ());
    Eigen::Affine3f rot_tf = Eigen::Affine3f::Identity();
    rot_tf.linear() = q.toRotationMatrix();
    // 4) 先把平面中心点旋转过去，再计算需要补多少 z 平移，才能让平面落到 z=0
    Eigen::Vector3f rotated_centroid = rot_tf * plane_centroid;
    float tz = -rotated_centroid.z();
    Eigen::Affine3f trans_tf = Eigen::Affine3f::Identity();
    trans_tf.translation() = Eigen::Vector3f(0.0f, 0.0f, tz);
    // 最终变换：先旋转，再平移
    final_transform_out = trans_tf * rot_tf;
}

// 输入 calibration_cloud，输出 roll / pitch / height，并把该点云矫正到水平且 Z=0
bool fitPlaneAndLevelCloudByIteration(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& calibration_cloud,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& iter_calibration_cloud,
    float& roll,
    float& pitch,
    float& height,
    PlaneInfo& planeInfo)
{
    if (!calibration_cloud || calibration_cloud->size() < 3) {
        std::cerr << "calibration_cloud is invalid." << std::endl;
        return false;
    }
    // 1. 先做一次 RANSAC 平面提取
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(1000);
    seg.setDistanceThreshold(0.02f);
    seg.setInputCloud(calibration_cloud);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
    seg.segment(*inliers, *coefficients);
    if (inliers->indices.empty()) {
        std::cerr << "plane fitting failed." << std::endl;
        return false;
    }

    // 2. 提取平面内点
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    extract.setInputCloud(calibration_cloud);
    extract.setIndices(inliers);
    extract.setNegative(false);
    extract.filter(*plane_cloud);
    if (plane_cloud->size() < 3) {
        std::cerr << "not enough plane points." << std::endl;
        return false;
    }
    // 3. 转成自定义结构，做迭代优化
    PlaneInfo plane_info;
    plane_info.points.reserve(plane_cloud->size());
    for (const auto& p : plane_cloud->points) {
        plane_info.points.emplace_back(p.x, p.y, p.z);
    }
    if (!iterationOptimalPlane(plane_info)) {
        std::cerr << "iterationOptimalPlane failed." << std::endl;
        return false;
    }
    // 4. 用优化后的中心点和法向量恢复平面方程 ax + by + cz + d = 0
    float a = plane_info.norm.x();
    float b = plane_info.norm.y();
    float c = plane_info.norm.z();
    float d = -plane_info.norm.dot(plane_info.center);
    // 5. 从平面法向量换算 roll / pitch
    // yaw 仅靠一个平面无法唯一确定
    pitch = std::atan2(-a, c);
    roll  = std::atan2(b, c);
    height = -d / c;

    // 由pitch,roll，height反推出abcd
    // a = -std::sin(pitch);
    // b =  std::sin(roll) * std::cos(pitch);
    // c =  std::cos(roll) * std::cos(pitch);
    // d = -height * c;

    for (const auto& p : plane_cloud->points){
        iter_calibration_cloud->points.push_back(p);
    }
    return true;
}

void level_camera_ground_cloud_strict(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& camera_ground_cloud,
    Eigen::Vector3f center,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& levelled_cloud,
    float roll,
    float pitch)
{
    Eigen::Affine3f rot_tf = Eigen::Affine3f::Identity();
    Eigen::Quaternionf q;
    EulerToQuaternion(0.0, roll, pitch, q);
    rot_tf.linear() = q.toRotationMatrix();
    pcl::PointCloud<pcl::PointXYZ>::Ptr rotated_all(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*camera_ground_cloud, *rotated_all, rot_tf);

    Eigen::Vector3f rotate_center = rot_tf * center;
    float z_offset = rotate_center[2];
    Eigen::Affine3f trans_tf = Eigen::Affine3f::Identity();
    trans_tf.translation() = Eigen::Vector3f(0.0f, 0.0f, -z_offset);
    pcl::transformPointCloud(*rotated_all, *levelled_cloud, trans_tf);
}

void ground_cloud_to_agv_cloud_by_for(const pcl::PointCloud<pcl::PointXYZ>::Ptr& camera_ground_cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& agv_cloud,float install_x,float install_y,float yaw)
{
    agv_cloud->clear();
    Eigen::Affine2d stereo_tf;
    stereo_tf = Eigen::Translation2d(install_x, install_y) * Eigen::Rotation2Dd(yaw);

    for (auto &point : camera_ground_cloud->points)
    {
        auto base_point = stereo_tf * Eigen::Vector2d(point.x, point.y);
        pcl::PointXYZ pt;
        pt.x = static_cast<float>(base_point.x());
        pt.y = static_cast<float>(base_point.y());
        pt.z = point.z;
        agv_cloud->points.push_back(pt);
    }

}

void ground_cloud_to_agv_cloud_by_pcl(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& camera_ground_cloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& agv_cloud,
    float install_x,
    float install_y,
    float yaw)
{
    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    transform.linear() =
        Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();  // 先旋转，绕Z
    transform.translation() = Eigen::Vector3f(install_x, install_y, 0.0f);    // 再平移x,y
    pcl::transformPointCloud(*camera_ground_cloud, *agv_cloud, transform);
}


int main()
{
    // 安装参数
    float install_x = 0;
    float install_y = 0;
    float install_z = 0.2;
    float roll_deg = 0;
    float pitch_deg = 0;
    float yaw_deg = 90;

    float roll = roll_deg * M_PI / 180.0f;
    float pitch = pitch_deg * M_PI / 180.0f;
    float yaw = yaw_deg * M_PI / 180.0f;

    PclHelper obj;

    std::string point_cloud_path = "/home/standard/code/pcl/data/point_cloud_20260410_171654.txt";

    pcl::PointCloud<pcl::PointXYZ>::Ptr origin_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    obj.loadTestPointCloudFromTXT(point_cloud_path,origin_cloud);

    // 光学坐标转换右手坐标
    pcl::PointCloud<pcl::PointXYZ>::Ptr origin_cloud_right_hand(new pcl::PointCloud<pcl::PointXYZ>);
    // optical_convert_right_hand_by_pcl(origin_cloud,origin_cloud_right_hand);
    optical_convert_right_hand_by_for(origin_cloud,origin_cloud_right_hand);

    //右手坐标转为相机地面坐标系，先r后p再z
    pcl::PointCloud<pcl::PointXYZ>::Ptr camera_ground_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    // right_hand_to_camera_ground_by_for(origin_cloud_right_hand, camera_ground_cloud, roll, pitch, install_z);
    right_hand_to_camera_ground_by_pcl(origin_cloud_right_hand, camera_ground_cloud, roll, pitch, install_z);

    // 截取地面区域
    pcl::PointCloud<pcl::PointXYZ>::Ptr calibration_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    obj.crop_domain(camera_ground_cloud,calibration_cloud,0.5,0,-0.05,0.5,0.5,0.5);

    //对标定点云进行拟合和矫正
    pcl::PointCloud<pcl::PointXYZ>::Ptr camera_ground_levelled(new pcl::PointCloud<pcl::PointXYZ>);
    Eigen::Vector4f plane_model;
    Eigen::Affine3f final_transform;
    // 通过两次计算矫正点云
    level_plane_to_z0_by_pcl_two_cal(
        calibration_cloud,
        plane_model,
        final_transform
    );
    // 对整片点云做矫正
    pcl::transformPointCloud(*camera_ground_cloud, *camera_ground_levelled, final_transform);

    // 通过一次计算矫正点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr levelled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr iter_calibration_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    PlaneInfo planeInfo;
    float height = 0.0f;
    bool ok = fitPlaneAndLevelCloudByIteration(
        calibration_cloud,
        iter_calibration_cloud,
        roll,
        pitch,
        height,
        planeInfo);
    // 根据得到的roll,pitch,height,camera_ground_cloud点云转到水平，且保证z=0;不建议用先平移后旋转的方法，因为c很小时，height的误差就很大;
    level_camera_ground_cloud_strict(camera_ground_cloud,planeInfo.center,levelled_cloud,roll,pitch);
    
    // 将点云坐标转换为车体坐标
    Eigen::Affine2d stereo_tf;
    stereo_tf = Eigen::Translation2d(install_x, install_y) * Eigen::Rotation2Dd(yaw);

    pcl::PointCloud<pcl::PointXYZ>::Ptr agv_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    ground_cloud_to_agv_cloud_by_for(levelled_cloud,agv_cloud,install_x,install_y,yaw);
    ground_cloud_to_agv_cloud_by_pcl(levelled_cloud,agv_cloud,install_x,install_y,yaw);
    



    // obj.cloud_viewer_simple(origin_cloud_right_hand);
    obj.savePointCloudToTxt(agv_cloud, "/home/standard/code/pcl/example/right_hand.txt");

    return 0;
}