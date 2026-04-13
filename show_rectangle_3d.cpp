#include "pcl_helper.h"
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/filters/crop_box.h>
#include <pcl/common/centroid.h>
#include <iostream>

// 存储数据
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori(new pcl::PointCloud<pcl::PointXYZ>);      // 原始点云
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>); // ROI过滤后的点云

pcl::PointCloud<pcl::PointXYZ>::Ptr filter_point(new pcl::PointCloud<pcl::PointXYZ>); // ROI过滤后的点云
pcl::PointCloud<pcl::PointXYZ>::Ptr outer_point(new pcl::PointCloud<pcl::PointXYZ>); // ROI过滤后的点云
pcl::PointCloud<pcl::PointXYZ>::Ptr outer2_point(new pcl::PointCloud<pcl::PointXYZ>); // ROI过滤后的点云



int main()
{
    PclHelper obj;

    float s = 0.1;
    int iter = 2000;
    double d = 2;
    double p = 0.3;
    double d_min = 2;
    int num_min = 10000;


    // 读取点云
    std::string path = "/home/standard/code/pcl/data/scene_1.pcd";

    obj.loadPCD(path,cloud_ori);

    // 首先进行统计滤波
    obj.FilterStatis(cloud_ori,50,1.0,filter_point,outer_point);

    // 去除地面点云
    pcl::PointIndices::Ptr index(new pcl::PointIndices());
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());
    obj.SegmentPlane(filter_point,index,coefficients);

    LOG(INFO) << "index:" << *index;
    LOG(INFO) << "coefficentes:" << *coefficients;

    //根据索引提取点云
    obj.ExtractIndices(filter_point,outer_point,outer2_point,index);

    //聚类
    std::vector<pcl::PointIndices> cluster_indices; // 聚类结果
    obj.EucCluster(2,outer2_point,cluster_indices,10000);
    obj.ClusterViewerByIndex(outer_point,outer2_point,cluster_indices);

    //obj.cloud_multi_viewer(outer_point,outer2_point);
    // obj.cloud_viewer_simple(cloud_ori);

    return 0;
}