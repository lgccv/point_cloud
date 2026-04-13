// 标定方法
#include <iostream>
#include <glog/logging.h>
#include <Eigen/Dense>
#include "pcl_helper.h"

pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori(new pcl::PointCloud<pcl::PointXYZ>);          // 点云原始数据
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori_translate(new pcl::PointCloud<pcl::PointXYZ>);          // 点云原始数据


int main()
{
    PclHelper m_pcl;
    m_pcl.loadTestPointCloudFromTXT("/home/standard/code/pcl/2026-2-6-11-26-7.36.depth_camera_origin_oba_camera_2.txt", cloud_ori);

    // 这里输入 m_pcl. 应该会有代码提示
    //m_pcl.cloud_viewer_simple(cloud_ori);

    //平移点云
    Eigen::Affine3f transform_translate = Eigen::Affine3f::Identity();
    transform_translate.translation() = Eigen::Vector3f(0,0,1);
    pcl::transformPointCloud(*cloud_ori, *cloud_ori_translate, transform_translate);
    // m_pcl.cloud_viewer_simple_by_two_color(cloud_ori,cloud_ori_translate);
    m_pcl.savePointCloudToTxt(cloud_ori_translate,"/home/standard/code/pcl/translate.txt");

    // 旋转点云
    Eigen::Affine3f transform_rotate = Eigen::Affine3f::Identity();
    transform_rotate.rotate(Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()));
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori_rotate(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*cloud_ori, *cloud_ori_rotate, transform_rotate);
    m_pcl.savePointCloudToTxt(cloud_ori_rotate,"/home/standard/code/pcl/rotate.txt");

    // 先按Z轴旋转，再按X轴旋转90度
    Eigen::Affine3f transform_rotate2 = Eigen::Affine3f::Identity();
    transform_rotate2.linear() = (Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitX()) * 
                              Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ())).toRotationMatrix();
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori_rotate2(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*cloud_ori, *cloud_ori_rotate2, transform_rotate2);
    m_pcl.savePointCloudToTxt(cloud_ori_rotate2,"/home/standard/code/pcl/rotate2.txt");

    // 先平移后再绕Z轴旋转90度
    Eigen::Affine3f transform_translate_rotate = Eigen::Affine3f::Identity();
    transform_translate_rotate.translate(Eigen::Vector3f(0, 0, 1));  // 先沿Z轴平移1
    transform_translate_rotate.rotate(Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()));  // 再绕Z轴旋转90度
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_translate_rotate(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*cloud_ori, *cloud_translate_rotate, transform_translate_rotate);
    m_pcl.savePointCloudToTxt(cloud_translate_rotate, "/home/standard/code/pcl/translate_rotate.txt");

    // 方式二：先平移后绕Z轴旋转90度
    Eigen::Affine3f transform_translate_rotate2 = Eigen::Affine3f::Identity();
    transform_translate_rotate2.translate(Eigen::Vector3f(0, 0, 1));  // 先沿Z轴平移1
    transform_translate_rotate2.linear() = (Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ())).toRotationMatrix();
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_translate_rotate2(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*cloud_ori, *cloud_translate_rotate2, transform_translate_rotate2);
    m_pcl.savePointCloudToTxt(cloud_translate_rotate2, "/home/standard/code/pcl/translate_rotate2.txt");


    // 先绕Z轴旋转90度，再向Z轴平移1
    Eigen::Affine3f transform_rotate_translate = Eigen::Affine3f::Identity();
    transform_rotate_translate.rotate(Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()));  // 先绕Z轴旋转90度
    transform_rotate_translate.translate(Eigen::Vector3f(0, 0, 1));  // 再沿Z轴平移1
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_rotate_translate(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*cloud_ori, *cloud_rotate_translate, transform_rotate_translate);
    m_pcl.savePointCloudToTxt(cloud_rotate_translate, "/home/standard/code/pcl/rotate_translate.txt");

    // 方式二：先绕Z轴旋转90度，再向Z轴平移1
    Eigen::Affine3f transform_rotate_translate2 = Eigen::Affine3f::Identity();
    transform_rotate_translate2.linear() = (Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ())).toRotationMatrix();
    transform_rotate_translate2.translate(Eigen::Vector3f(0, 0, 1));  // 再沿Z轴平移1
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_rotate_translate2(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*cloud_ori, *cloud_rotate_translate2, transform_rotate_translate2);
    m_pcl.savePointCloudToTxt(cloud_rotate_translate2, "/home/standard/code/pcl/rotate_translate2.txt");


    // 旋转一个点
    Eigen::Vector3f pt(1.0,0,0);
    Eigen::Matrix3f rot_correct = (Eigen::AngleAxisf(0, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(90*M_PI/180.0f, Eigen::Vector3f::UnitY())).toRotationMatrix();
    Eigen::Vector3f output =  rot_correct * pt;
    LOG(INFO) << "output:" << output;

    // 平移一个点
    pt = Eigen::Vector3f(1.0,0,0);
    Eigen::Vector3f t(1.0,0,0);
    Eigen::Vector3f output_translate = pt + t;
    LOG(INFO) << "output_translate:" << output_translate;

    // 先平移后旋转
    pt = Eigen::Vector3f(1.0,0,0);
    Eigen::Vector3f output_translate_rotate = rot_correct * (pt + t);
    LOG(INFO) << "output_translate_rotate:" << output_translate_rotate;

    // 先旋转后平移
    Eigen::Vector3f output_rotate_translate = (rot_correct * pt) + t;
    LOG(INFO) << "output_rotate_translate:" << output_rotate_translate;

    // Matrix3f 和 Affine3f 有什么区别，两者又如何联系
    // Matrix3f 是 3×3 矩阵，常用来表示旋转/缩放/剪切等线性变换；不能直接表示平移。
    // Affine3f 是 4×4 的仿射变换（齐次矩阵），同时包含线性部分和位移，可表示旋转+平移。
    // T.linear() = R


    ////////////////2D点的旋转关系/////////////////////
    Eigen::Vector2f point_2d(1.0,0);
    // 只平移
    Eigen::Vector2f t1(1.0,0);
    Eigen::Vector2f output_2d = point_2d + t1;
    LOG(INFO) << "output_2d:" << output_2d;

    // 只旋转
    Eigen::Rotation2Df rot(M_PI / 2); //顺时针旋转90度
    Eigen::Matrix2f rotate_2d = rot.toRotationMatrix();
    Eigen::Vector2f output_rotate_2d = rot*point_2d;
    LOG(INFO) << "output_rotate_2d:" << output_rotate_2d;

    // 先旋转后平移
    Eigen::Affine2f stereo_tf;
    stereo_tf = Eigen::Translation2f(1.0f,0.0f) * Eigen::Rotation2Df(90.0f*M_PI/180.0f);
    Eigen::Vector2f rotate_and_translate = stereo_tf * point_2d;
    LOG(INFO) << "rotate_and_translate:" << rotate_and_translate;

    // 先平移后旋转
    stereo_tf = Eigen::Rotation2Df(90.0f*M_PI/180.0f) * Eigen::Translation2f(1.0f,0.0f);
    Eigen::Vector2f translate_and_rotate = stereo_tf * point_2d;
    LOG(INFO) << "translate_and_rotate:" << translate_and_rotate;
    return 0;
}