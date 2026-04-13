// 计算碰撞点
# include <iostream>
#include <cmath>
#include <cstdint>
#include <vector>
#include <filesystem>
#include <ctime>
#include <sstream>
#include <fstream>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "param.h"
#include <glog/logging.h>
#include "numeric.h"
#include <pcl/visualization/pcl_visualizer.h>
#include "ground_plane_map.hpp"
#include "layer_coarse_map.h"

void show_point_cloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& point_cloud,std::vector<RectangularCuboid> combine_RectangularCuboid)
{
        // ============ PCL 可视化 ============
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("Point Cloud and Rack Filter Models"));
    viewer->setBackgroundColor(0.1, 0.1, 0.1);
    
    // 添加点云（白色）
    pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> cloud_color(point_cloud, 255, 255, 255);
    viewer->addPointCloud<pcl::PointXYZ>(point_cloud, cloud_color, "point_cloud");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "point_cloud");
    
    // 添加坐标系
    viewer->addCoordinateSystem(1.0);
    
    // 为每个矩形框绘制立方体线框
    for (size_t i = 0; i < combine_RectangularCuboid.size(); ++i) {
        const auto& cuboid = combine_RectangularCuboid[i];
        
        // 计算立方体的8个顶点
        double half_l = cuboid.length / 2.0;
        double half_w = cuboid.width / 2.0;
        double half_h = cuboid.height / 2.0;
        
        Eigen::Vector3d center = cuboid.center_point;
        Eigen::Vector3d nx = cuboid.normal_vector_x;
        Eigen::Vector3d ny = cuboid.normal_vector_y;
        Eigen::Vector3d nz = cuboid.normal_vector_z;
        
        // 8个顶点
        std::vector<Eigen::Vector3d> vertices(8);
        vertices[0] = center - half_l * nx - half_w * ny - half_h * nz;  // 左下后
        vertices[1] = center + half_l * nx - half_w * ny - half_h * nz;  // 右下后
        vertices[2] = center + half_l * nx + half_w * ny - half_h * nz;  // 右上后
        vertices[3] = center - half_l * nx + half_w * ny - half_h * nz;  // 左上后
        vertices[4] = center - half_l * nx - half_w * ny + half_h * nz;  // 左下前
        vertices[5] = center + half_l * nx - half_w * ny + half_h * nz;  // 右下前
        vertices[6] = center + half_l * nx + half_w * ny + half_h * nz;  // 右上前
        vertices[7] = center - half_l * nx + half_w * ny + half_h * nz;  // 左上前
        
        auto [r, g, b] = cuboid.color;
        
        // 绘制12条边
        // 底面4条边
        viewer->addLine(pcl::PointXYZ(vertices[0][0], vertices[0][1], vertices[0][2]),
                        pcl::PointXYZ(vertices[1][0], vertices[1][1], vertices[1][2]),
                        r, g, b, "line_" + std::to_string(i) + "_0");
        viewer->addLine(pcl::PointXYZ(vertices[1][0], vertices[1][1], vertices[1][2]),
                        pcl::PointXYZ(vertices[2][0], vertices[2][1], vertices[2][2]),
                        r, g, b, "line_" + std::to_string(i) + "_1");
        viewer->addLine(pcl::PointXYZ(vertices[2][0], vertices[2][1], vertices[2][2]),
                        pcl::PointXYZ(vertices[3][0], vertices[3][1], vertices[3][2]),
                        r, g, b, "line_" + std::to_string(i) + "_2");
        viewer->addLine(pcl::PointXYZ(vertices[3][0], vertices[3][1], vertices[3][2]),
                        pcl::PointXYZ(vertices[0][0], vertices[0][1], vertices[0][2]),
                        r, g, b, "line_" + std::to_string(i) + "_3");
        
        // 顶面4条边
        viewer->addLine(pcl::PointXYZ(vertices[4][0], vertices[4][1], vertices[4][2]),
                        pcl::PointXYZ(vertices[5][0], vertices[5][1], vertices[5][2]),
                        r, g, b, "line_" + std::to_string(i) + "_4");
        viewer->addLine(pcl::PointXYZ(vertices[5][0], vertices[5][1], vertices[5][2]),
                        pcl::PointXYZ(vertices[6][0], vertices[6][1], vertices[6][2]),
                        r, g, b, "line_" + std::to_string(i) + "_5");
        viewer->addLine(pcl::PointXYZ(vertices[6][0], vertices[6][1], vertices[6][2]),
                        pcl::PointXYZ(vertices[7][0], vertices[7][1], vertices[7][2]),
                        r, g, b, "line_" + std::to_string(i) + "_6");
        viewer->addLine(pcl::PointXYZ(vertices[7][0], vertices[7][1], vertices[7][2]),
                        pcl::PointXYZ(vertices[4][0], vertices[4][1], vertices[4][2]),
                        r, g, b, "line_" + std::to_string(i) + "_7");
        
        // 连接上下面的4条边
        viewer->addLine(pcl::PointXYZ(vertices[0][0], vertices[0][1], vertices[0][2]),
                        pcl::PointXYZ(vertices[4][0], vertices[4][1], vertices[4][2]),
                        r, g, b, "line_" + std::to_string(i) + "_8");
        viewer->addLine(pcl::PointXYZ(vertices[1][0], vertices[1][1], vertices[1][2]),
                        pcl::PointXYZ(vertices[5][0], vertices[5][1], vertices[5][2]),
                        r, g, b, "line_" + std::to_string(i) + "_9");
        viewer->addLine(pcl::PointXYZ(vertices[2][0], vertices[2][1], vertices[2][2]),
                        pcl::PointXYZ(vertices[6][0], vertices[6][1], vertices[6][2]),
                        r, g, b, "line_" + std::to_string(i) + "_10");
        viewer->addLine(pcl::PointXYZ(vertices[3][0], vertices[3][1], vertices[3][2]),
                        pcl::PointXYZ(vertices[7][0], vertices[7][1], vertices[7][2]),
                        r, g, b, "line_" + std::to_string(i) + "_11");
        
        // 设置线宽
        for (int j = 0; j < 12; ++j) {
            viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 2,
                                                "line_" + std::to_string(i) + "_" + std::to_string(j));
        }
    }
    
    // 设置初始视角
    viewer->initCameraParameters();
    viewer->setCameraPosition(0, -10, 5, 0, 0, 0, 0, 0, 1);
    
    std::cout << "\n========== 可视化说明 ==========" << std::endl;
    std::cout << "白色点: 原始点云" << std::endl;
    std::cout << "红色框: rack_filt_model[0]" << std::endl;
    std::cout << "绿色框: rack_filt_model[1]" << std::endl;
    std::cout << "蓝色框: rack_filt_model[2]" << std::endl;
    std::cout << "黄色框: rack_filt_model[3]" << std::endl;
    std::cout << "紫色框: rack_filt_model[4]" << std::endl;
    std::cout << "按 'q' 退出可视化窗口" << std::endl;
    std::cout << "================================\n" << std::endl;
    
    // 可视化循环
    while (!viewer->wasStopped()) {
        viewer->spinOnce(100);
    }
}

bool loadTestPointCloudFromTXT(std::string file_path,pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr) 
{
    std::ifstream file;
	file.open(file_path);
	if (!file.is_open()) {
        LOG(WARNING) << "Could not open any test data file, using synthetic data instead";
        return false;
    }
	LOG(INFO) << "Loading point cloud data from: " << file_path;

    std::string line;
    int line_count = 0;
    int valid_points = 0;

    float x_min = std::numeric_limits<float>::max();
    float x_max = std::numeric_limits<float>::min();
    float y_min = std::numeric_limits<float>::max();
    float y_max = std::numeric_limits<float>::min();
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::min();

    while (std::getline(file, line)) {
        line_count++;
        std::istringstream iss(line);
        float x, y, z;

        if (iss >> x >> y >> z) {
            // TXT文件数据已经是米为单位，直接使用
            pcl::PointXYZ point;
            point.x = x;
            point.y = y;
            point.z = z;
            cloud_ptr->points.push_back(point);
            valid_points++;

            x_min = std::min(x_min, x);
            x_max = std::max(x_max, x);
            y_min = std::min(y_min, y);
            y_max = std::max(y_max, y);
            z_min = std::min(z_min, z);
            z_max = std::max(z_max, z);
        }
    }

    cloud_ptr->width = cloud_ptr->points.size();
    cloud_ptr->height = 1;
    cloud_ptr->is_dense = true;

    file.close();
    return true;
}

// 保存点云到 TXT 文件
void savePointCloudToTxt(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr,const std::string &filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }
	
    for (const auto &point : cloud_ptr->points) {
        file << point.x << " " << point.y << " " << point.z << "\n";
    }

    file.close();
    LOG(INFO) << "Saved point cloud to " << filename << " (" << cloud_ptr->points.size() << " points)\n";
}




int main()
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr output_point_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    std::string cfg_path = "/home/standard/project/经典数据集/sros/log/cfg.ini";
    std::string dev_cfg_path = "/home/standard/project/经典数据集/sros/log/dev_cfg.ini";
    std::string point_cloud_path = "/home/standard/project/经典数据集/sros/log/avoid_obs_2.0/2026-1-23-15-48-55.22.depth_camera_origin.txt";
    
    loadTestPointCloudFromTXT(point_cloud_path,point_cloud);

    pcl::ApproximateVoxelGrid<pcl::PointXYZ> voxel_mid;
    voxel_mid.setInputCloud(point_cloud);
    voxel_mid.setLeafSize(0.025f, 0.05f, 0.005f);  // 中等粒度采样
    voxel_mid.filter(*output_point_cloud);

    for (size_t i = 0; i < point_cloud->size(); i += 5) {  // 每5个点取1个
        output_point_cloud->push_back(point_cloud->points[i]);
}

    show_point_cloud(output_point_cloud,combine_RectangularCuboid);

    return 0;
}