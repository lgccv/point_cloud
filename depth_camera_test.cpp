#include <glog/logging.h>
#include <Eigen/Dense>
#include <iostream>
#include "pcl_helper.h"
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <vector>
#include <algorithm>

pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori(new pcl::PointCloud<pcl::PointXYZ>);          // 点云原始数据
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filter(new pcl::PointCloud<pcl::PointXYZ>);       // 统计滤波的结果数据
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_other(new pcl::PointCloud<pcl::PointXYZ>);        // 统计滤波结果的反向数据
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filter_voxel(new pcl::PointCloud<pcl::PointXYZ>); // 统计滤波结果的反向数据
pcl::PointCloud<pcl::PointXYZ>::Ptr crop_domain_cloud(new pcl::PointCloud<pcl::PointXYZ>);  // 统计滤波结果的反向数据
Eigen::Vector4f plane_model;
pcl::PointCloud<pcl::PointXYZ>::Ptr rotated_cloud(new pcl::PointCloud<pcl::PointXYZ>);    // 转平以后的点
pcl::PointCloud<pcl::PointXYZ>::Ptr translated_cloud(new pcl::PointCloud<pcl::PointXYZ>); // 平移后的点云
pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud1(new pcl::PointCloud<pcl::PointXYZ>);  // 避障点云
pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud2(new pcl::PointCloud<pcl::PointXYZ>);
pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud_post(new pcl::PointCloud<pcl::PointXYZ>);     // 避障点云
pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud_post_out(new pcl::PointCloud<pcl::PointXYZ>); // 避障点云

pcl::PointCloud<pcl::PointXYZ>::Ptr front_cloud(new pcl::PointCloud<pcl::PointXYZ>); // 避障点云
pcl::PointCloud<pcl::PointXYZ>::Ptr back_cloud(new pcl::PointCloud<pcl::PointXYZ>);  // 避障点云

pcl::PointCloud<pcl::PointXYZ>::Ptr result_cloud(new pcl::PointCloud<pcl::PointXYZ>); // 避障点云

int main()
{
    PclHelper m_pclhelper;

    // m_pclhelper.LoadPLY("/home/standard/code/sros-core/modules/point_cloud_process/algorithm/debug_4_obstacle.ply",cloud_ori);

    bool flag;
    flag = m_pclhelper.loadTestPointCloudFromTXT("/home/standard/code/sros-core/modules/point_cloud_process/test_data/2026-1-6-18-39-53.5.depth_camera_origin.txt",cloud_ori);
    m_pclhelper.savePointCloudToTxt(cloud_ori,"./cloud_ori.txt");

    // 1.读取点云，滤波，降采样
    std::string fold_path = "/home/standard/project/避障排查/停了又走/data/avoid_obs_2.0";

    int ng = 0;
    int ok = 0;
    // 遍历文件夹，找到所有带 camera_origin.txt 的文件
    std::vector<std::string> file_list;
    for (const auto& entry : std::filesystem::directory_iterator(fold_path))
    {
        if (entry.is_regular_file())
        {
            std::string filename = entry.path().filename().string();
            if (filename.find("camera_origin.txt") != std::string::npos)
            {
                file_list.push_back(entry.path().string());
            }
        }
    }
    // 排序文件列表
    std::sort(file_list.begin(), file_list.end());
    LOG(INFO) << "找到 " << file_list.size() << " 个 camera_origin.txt 文件";

    // 循环处理每个文件
    for (const auto& path : file_list)
    {
        std::string path0 = "/home/standard/project/避障排查/停了又走/data/avoid_obs_2.0/2025-12-29-17-48-9.362.depth_camera_origin.txt";
        LOG(INFO) << "处理文件: " << path;
        m_pclhelper.loadTestPointCloudFromTXT(path0, cloud_ori);
        uint64_t start_time = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6;
        m_pclhelper.VoxelGrid(cloud_ori, cloud_filter_voxel);
        //LOG(INFO) << "cost_time_2:" << static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6 - start_time;

        // 2.截取区域，拟合地面
        start_time = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6;
        m_pclhelper.crop_domain(cloud_filter_voxel, crop_domain_cloud, 1.25, 0, 0, 1.5, 100, 100);
        //LOG(INFO) << "cost_time_3:" << static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6 - start_time;

        start_time = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6;
        float delta_pitch = 0;
        float delta_roll = 0;
        float delta_height = 0;
        m_pclhelper.SegmentGround(crop_domain_cloud, plane_model, delta_pitch, delta_roll, delta_height);
        //LOG(INFO) << "plane_model" << plane_model;
        //LOG(INFO) << "cost_time_4:" << static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6 - start_time;

        // 3、将点云转平（先平移后旋转）
        start_time = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6;
        Eigen::Vector3f normal(plane_model[0], plane_model[1], plane_model[2]);
        float d = plane_model[3];
        normal.normalize(); // 归一化

        // ========== 第一步：平移点云，使平面经过原点 ==========
        Eigen::Affine3f translate_transform = Eigen::Affine3f::Identity();
        Eigen::Vector3f translation = d * normal; // 平移向量（去掉负号）
        translate_transform.translation() = translation;
        // LOG(INFO) << "平移向量: [" << translation[0] << ", " << translation[1] << ", " << translation[2] << "]";

        // 应用平移变换
        pcl::PointCloud<pcl::PointXYZ>::Ptr translated_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::transformPointCloud(*cloud_ori, *translated_cloud, translate_transform);

        // ========== 第二步：旋转点云，使平面法向量与Z轴对齐 ==========
        // 目标法向量（z轴方向）
        Eigen::Vector3f target(0, 0, 1);

        // 计算旋转轴 = normal × target
        Eigen::Vector3f rotation_axis = normal.cross(target);

        // 计算旋转角
        float rotation_angle = std::acos(normal.dot(target));

        // 创建旋转矩阵
        Eigen::Affine3f rotate_transform = Eigen::Affine3f::Identity();

        // 如果旋转轴不为零（法向量不已经是垂直的）
        if (rotation_axis.norm() > 1e-6)
        {
            rotation_axis.normalize();
            Eigen::AngleAxisf aa(rotation_angle, rotation_axis);
            rotate_transform.rotate(aa);
            // LOG(INFO) << "旋转轴: [" << rotation_axis[0] << ", " << rotation_axis[1] << ", " << rotation_axis[2] << "]";
            // LOG(INFO) << "旋转角度: " << rotation_angle * 180.0 / M_PI << " 度";
        }

        // 应用旋转变换（在平移后的点云上）
        pcl::transformPointCloud(*translated_cloud, *rotated_cloud, rotate_transform);
        //LOG(INFO) << "cost_time_5:" << static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6 - start_time;

        // LOG(INFO) << "变换完成:先平移使平面过原点,再旋转使法向量与Z轴对齐";
        //  m_pclhelper.cloud_viewer_simple(rotated_cloud);

        m_pclhelper.cloud_viewer_simple(rotated_cloud);
        //m_pclhelper.savePointCloudToTxt(rotated_cloud,"test.txt");
        // 4.分区域处理
        start_time = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6;
        m_pclhelper.crop_domain_by_axis(rotated_cloud, front_cloud, 0, 1.5, "x");
        m_pclhelper.crop_domain_by_axis(rotated_cloud, back_cloud, 1.5, 3, "x");
        float threshold = 0.03;
        m_pclhelper.crop_domain_by_axis(front_cloud, obstacle_cloud1, threshold, 2, "z");
        m_pclhelper.crop_domain_by_axis(back_cloud, obstacle_cloud2, threshold + 0.03, 2, "z");
        *obstacle_cloud1 += *obstacle_cloud2; // 结果在 obstacle_cloud1 中

        //m_pclhelper.cloud_multi_viewer(front_cloud,obstacle_cloud1);
        //m_pclhelper.cloud_multi_viewer(back_cloud,obstacle_cloud2);

        //m_pclhelper.cloud_viewer_simple(obstacle_cloud1);
        //LOG(INFO) << "cost_time_6:" << static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6 - start_time;

        // 5.后处理
        m_pclhelper.FilterStatis(obstacle_cloud1,20,10,obstacle_cloud_post,obstacle_cloud_post_out);
        // m_pclhelper.cloud_multi_viewer(rotated_cloud,obstacle_cloud_post);

        // 6.聚类处理
        

        LOG(INFO) << "result :" << obstacle_cloud_post->points.size();

        if (obstacle_cloud_post ->points.size() > 0)
            ng = ng + 1;
        else
            ok = ok + 1;
        // LOG(INFO) << "cost_time:" << static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) / 1e6 - start_time;
        // m_pclhelper.cloud_viewer_simple_by_two_color(obstacle_cloud1,obstacle_cloud_post);
    }
    LOG(INFO) << "ng:" << ng;
    LOG(INFO) << "ok:" << ok;
    return 0;
}
