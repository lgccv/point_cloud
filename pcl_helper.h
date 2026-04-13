#ifndef PCL_HELPER_H
#define PCL_HELPER_H

# include <pcl/io/ply_io.h>
# include <pcl/io/pcd_io.h>
# include <pcl/point_types.h>
# include <pcl/point_cloud.h>
# include <string>
# include <vector>
# include <glog/logging.h>
# include <pcl/common/transforms.h>
# include <Eigen/Dense>
# include <Eigen/Geometry>


// boost::shared_ptr<pcl::PointCloud<pcl::PointXYZ>>
class PclHelper {
public:
    PclHelper();
    ~PclHelper();

    bool loadTestPointCloudFromTXT(std::string file_path,pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr);
    bool LoadPLY(const std::string& save_file, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr);
    bool loadPCD(const std::string &filename,pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr);
    bool WritePCD(const std::string& save_file, pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr);
    void savePointCloudToTxt(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr,const std::string &filename);

    void cloud_viewer_simple(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr);
    void ClusterViewerByIndex(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_plane_ptr, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, std::vector<pcl::PointIndices>& cluster_indices_ptr);
    void cloud_multi_viewer(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_1, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_2);
    void cloud_viewer_simple_by_two_color(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr1,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr2);

    void TransformPointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& transformed_cloud,Eigen::Affine3f transform_2);
    Eigen::Affine3f gen_matrix();

    // 通过(x,y,x,length,width,height),创建8个点
    void CreateLine(float cx,float cy,float cz,float length,float width,float height,pcl::PointXYZ &pt1,pcl::PointXYZ &pt2,pcl::PointXYZ &pt3,pcl::PointXYZ &pt4,pcl::PointXYZ &pt5,pcl::PointXYZ& pt6,pcl::PointXYZ& pt7,pcl::PointXYZ& pt8);

    // 直通滤波
    void PassThrough(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter);
    // 体素滤波
    void VoxelGrid(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter);
    // 计算点云密度
    float CalcDensity(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, float dist_max);
    // 半径滤波
    void FilterRadius(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,double r, int num_min,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_other);
    // 统计滤波
    void FilterStatis(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,int k, double std_v,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_other);
    // 索引滤波
    void ExtractIndices(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_model,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_out,pcl::PointIndices::Ptr inliers);
    // 平面分割
    void SegmentPlane(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointIndices::Ptr inliers,pcl::ModelCoefficients::Ptr coefficients);
    // 地面分割
    void SegmentGround(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,Eigen::Vector4f& plane_model,float& delta_pitch,float& delta_roll, float& delta_height);
    // 计算法线
    void CalcNormals(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr, pcl::PointCloud<pcl::Normal>::Ptr &normals_ptr, double R);
    // 计算FPFH
    void CalcFPFH(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, pcl::PointCloud<pcl::Normal>::Ptr& normals_ptr, pcl::PointCloud<pcl::FPFHSignature33>::Ptr &fpfh_ptr, double R);
    // 欧氏聚类
    void EucCluster(float d_min, pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr, std::vector<pcl::PointIndices> &cluster_indices_ptr, int num_min);
    // 边界提取
    void CalcBoundary(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, pcl::PointCloud<pcl::Normal>::Ptr& normals_ptr,pcl::PointCloud<pcl::Boundary>::Ptr& bound_ptr);
    // 计算凸包
    void ConvexHull(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_hull,std::vector<pcl::Vertices> &polygons);
    // SAC 粗配准
    void SacAlign(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_source_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_target_ptr,pcl::PointCloud<pcl::FPFHSignature33>::Ptr& fpfh_source_ptr,pcl::PointCloud<pcl::FPFHSignature33>::Ptr& fpfh_target_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_fpfh_ptr);
    // ICP 配准
    void IcpAlign(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_source_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_target_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_output_ptr);
    // NDT 配准
    void NdtAlign(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_source_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_target_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_output_ptr);

    // crop_domain
    void crop_domain(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& output_cloud,float cx, float cy, float cz,float length, float width, float height);
    // 通过 Z 向截取图像
    void crop_domain_by_axis(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& output_cloud,float min_height,float max_height,std::string axis);
    // 计算中心点
    void area_center(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,Eigen::Vector4f& centroid);
public:
    bool enable_console_output = true;
    bool enable_debug_ = true;
};

#endif

#ifndef QUAT_EULER
#define QUAT_EULER

#include <Eigen/Dense>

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

#endif  // QUAT_EULER