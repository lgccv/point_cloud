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

// 添加缺失的宏定义
#define COLLIDE_RESULT_RECORDER_DIR "/tmp/collide_result/"

// 添加缺失的函数
static std::tm* getCurrTime() {
    std::time_t now = std::time(nullptr);
    return std::localtime(&now);
}

std::vector<Eigen::Vector3f> points_for_display_;          // 经过坐标旋转后的原始点云缓存
std::vector<Eigen::Vector3f> points_for_cliff_detection_;  // 经过坐标旋转后的原始点云缓存

Eigen::Quaternionf rotate_;
float install_height_ = 0.0f;
float min_height_ = 0.03f;
float max_height_ = 3.0f;
float max_detect_dist_ = 2.0f;
const float mid_height_ = 0.06f;          // 区分低矮物体和高处物体,一般不需要设置，程序默认
const float map_length = 2.5f;            // 生成平面长度方向（相机前向X值）
const float map_width = 3.0f;             // 生成平面水平方向（相机Y值）
const float ground_resolution = 0.005f;   // 地面网格分辨率
const float high_map_resolution = 0.10f;  // 在高度方向上生成地图分辨率
const int dimension = 8;                  // 低矮物体检测高度维度
bool enable_cliff_detect_ = false;

std::shared_ptr<GroundPlaneMap> ground_map_;
std::shared_ptr<LayerCoarseMap> high_coarse_map_;
std::shared_ptr<LayerCoarseMap> low_coarse_map_;


void buildLocalMap(const std::vector<StereoPoint> &stereo_points,int length, int width) {
    const std::vector<StereoPoint> &vertices = stereo_points;
    Eigen::Quaternionf initial_quat_offset, height_initial;
    EulerToQuaternion(0, 0, M_PI / 180.0,
                      initial_quat_offset);  // 将D435故意向上倾斜，来使远处的特征高度阈值变大。
    EulerToQuaternion(0, 0, -2 * M_PI / 180.0,
                      height_initial);  // 将D435故意向下倾斜，来使远处的特征高度阈值变大。
    auto real_rotate = initial_quat_offset * rotate_;

    const int REDUCED_WIDTH = width / 2;
    // 定义用于前端显示的点云的尺寸
    constexpr int POINT_CLOUD_DISPLAY_WIDTH = 80;
    constexpr int POINT_CLOUD_DISPLAY_LENGTH = 60;
    // 定义抽取点云时的步进长度
    const int STEP_W = REDUCED_WIDTH / POINT_CLOUD_DISPLAY_WIDTH;
    const int STEP_L = length / POINT_CLOUD_DISPLAY_LENGTH;

    const int STEP_W_CLIFF = STEP_W / 2;
    const int STEP_L_CLIFF = STEP_L / 2;
    points_for_display_.clear();
    points_for_display_.reserve(REDUCED_WIDTH * length);
    points_for_cliff_detection_.clear();
    points_for_cliff_detection_.reserve(REDUCED_WIDTH * length);

    // 深度相机数据尺寸：width/length = 640/480
    for (int j = 0; j < length; ++j) {
        for (int i = 0; i < width; i += 2) {
            if ((j * width + i) > vertices.size()){
                continue;
            }
            const StereoPoint &vertice = vertices[j * width + i];
            if (!std::isfinite(vertice.point[0]) || !std::isfinite(vertice.point[1]) ||
                !std::isfinite(vertice.point[2])) {
            } else if (math::isZero(vertice.point[0]) && math::isZero(vertice.point[1]) &&
                       math::isZero(vertice.point[2])) {
            } else {
                Eigen::Vector3f world_point =
                    real_rotate *
                    Eigen::Vector3f(vertice.point[0], vertice.point[1], vertice.point[2]);
                //Eigen::Vector3f world_point = real_rotate * Eigen::Vector3f(0.255, -0.203296, 0.150713);
                world_point[2] += install_height_;
                // 只需要限定水平距离即可
                if (world_point[0] < max_detect_dist_) {
                    if (enable_cliff_detect_) {
                        // 悬崖检测的点云（低于地面）
                        if (!(j % STEP_W_CLIFF) && !(i % STEP_L_CLIFF)) {
                            if (world_point[0] < 2 && world_point[2] < 0) {
                                points_for_cliff_detection_.push_back(world_point);
                            }
                        }
                    }
                    // if (!(j % 8) && !(i % 8) && world_point[2] > min_height_) {
                    //     points_for_display_.push_back(world_point);
                    // }
                    // 先判断是否在范围内。
                    points_for_display_.push_back(world_point);
                    if (high_coarse_map_->inMap(world_point[0], world_point[1])) {
                        if (high_coarse_map_->inHeight(world_point[2])) {
                            world_point = height_initial * world_point;
                            high_coarse_map_->addPoint(world_point[0], world_point[1], world_point);
                        } else {
                            if (low_coarse_map_->inHeight(world_point[2])) {
                                low_coarse_map_->addPoint(world_point[0], world_point[1],
                                                          world_point);
                            }
                            if (ground_map_->inHeight(world_point[2])) {
                                ground_map_->addPoint(world_point[0], world_point[1], world_point);
                            }
                        }
                    }
                }
            }
        }
    }
}


void computeObstaclePoints(const std::vector<StereoPoint> &points,int length, int width,StdPoints &oba_points) {
    high_coarse_map_->clear();
    low_coarse_map_->clear();
    ground_map_->clear();
    buildLocalMap(points, length, width);
    int length_int = high_coarse_map_->length();
    int width_int = high_coarse_map_->width();
    int low_size = 0;
    int high_size = 0;

    // 此处的width_int和length_int 在实际应用中的取值通常不大(～30)
    for (int l = 0; l < width_int; ++l) {
        for (int i = 0; i < length_int; ++i) {
            std::vector<Eigen::Vector3f> &high_cell = high_coarse_map_->index(i, l);
            if (!high_cell.empty()) {
                if (high_cell.size() >= 3) {
                    for (auto &high : high_cell) {
                        oba_points.emplace_back(high);
                    }
                    continue;
                }
                continue;
            }

            std::vector<Eigen::Vector3f> &low_cell = low_coarse_map_->index(i, l);
            if (low_cell.size() >= 3) {
                std::vector<Eigen::Vector3f> real_points;
                for (const Eigen::Vector3f &low : low_cell) {
                    int coord_x = ground_map_->coordX(low[0]);
                    int coord_y = ground_map_->coordY(low[1]);
                    uint16_t state = 0;
                    for (int j = -1; j < 2; ++j) {
                        for (int k = -1; k < 2; ++k) {
                            if (ground_map_->inGrid(coord_x + j, coord_y + k)) {
                                state = state | ground_map_->index(coord_x + j, coord_y + k);
                            }
                        }
                    }
                    int incre = ground_map_->heightStepCount(state);
                    int ratio = floorf(fabs(low[2]) / mid_height_ * dimension);
                    ratio = std::min(ratio, dimension - 1);
                    if (incre >= ratio) {
                        real_points.push_back(low);
                    }
                }
                if (real_points.size() >= 3) {
                    for (auto &point : real_points) {
                        oba_points.emplace_back(point);
                    }
                }
            }
        }
    }
}


float read_cfg(std::string cfg_path,std::string key_)
{
    // 读取配置文件
    float value = 0;
    std::ifstream cfg_file(cfg_path);
    if (cfg_file.is_open()) {
        std::string line;
        while (std::getline(cfg_file, line)) {
            // 分割每行，格式为 key,description,value
            size_t first_comma = line.find(',');
            if (first_comma != std::string::npos) {
                std::string key = line.substr(0, first_comma);
                // 找到第二个逗号，获取value
                size_t second_comma = line.find(',', first_comma + 1);
                if (second_comma != std::string::npos) {
                    std::string value_str = line.substr(second_comma + 1);
                    
                    if (key == key_) {
                        value = std::stof(value_str);
                        std::cout << "读取到:"<<key_<< ":" << value << std::endl;
                    }
                }
            }
        }
        cfg_file.close();
    } else {
        std::cerr << "无法打开配置文件: " << cfg_path << std::endl;
    }

    return value;
}

// 读取dev_cfg.ini（JSON格式）中指定设备的配置项
float read_dev_cfg(const std::string& cfg_path, const std::string& device_name, const std::string& key)
{
    float value = 0;
    std::ifstream cfg_file(cfg_path);
    if (!cfg_file.is_open()) {
        std::cerr << "无法打开配置文件: " << cfg_path << std::endl;
        return value;
    }

    std::string content((std::istreambuf_iterator<char>(cfg_file)),
                         std::istreambuf_iterator<char>());
    cfg_file.close();

    // 查找设备名称
    std::string device_pattern = "\"" + device_name + "\":";
    size_t device_pos = content.find(device_pattern);
    if (device_pos == std::string::npos) {
        std::cerr << "未找到设备: " << device_name << std::endl;
        return value;
    }

    // 查找设备块的结束位置（下一个同级的 "xxx": 或文件末尾）
    size_t device_end = content.find("\n    \"", device_pos + device_pattern.length());
    if (device_end == std::string::npos) {
        device_end = content.length();
    }

    // 在设备块中查找key
    std::string key_pattern = "\"" + key + "\":";
    size_t key_pos = content.find(key_pattern, device_pos);
    if (key_pos == std::string::npos || key_pos > device_end) {
        std::cerr << "在设备 " << device_name << " 中未找到配置项: " << key << std::endl;
        return value;
    }

    // 提取值
    size_t value_start = key_pos + key_pattern.length();
    // 跳过空格
    while (value_start < content.length() && (content[value_start] == ' ' || content[value_start] == '"')) {
        value_start++;
    }
    
    size_t value_end = value_start;
    while (value_end < content.length() && content[value_end] != '"' && content[value_end] != ',' && content[value_end] != '\n') {
        value_end++;
    }

    std::string value_str = content.substr(value_start, value_end - value_start);
    try {
        value = std::stof(value_str);
        std::cout << "读取到 [" << device_name << "] " << key << ": " << value << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "解析值失败: " << value_str << ", 错误: " << e.what() << std::endl;
    }

    return value;
}

void computeQuatWithoutYaw(const Eigen::Quaternionf &input_rotate,
                                                    Eigen::Quaternionf &output_rotate) {
    double yaw, roll, pitch;
    QuaternionToEuler(input_rotate, yaw, roll, pitch);
    EulerToQuaternion(0.0, roll, pitch, output_rotate);
}

StdPoints pclToStdPoints(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud) {
    StdPoints points;
    points.reserve(cloud->points.size());
    for (const auto &p : cloud->points) {
        points.emplace_back(p.x, p.y, p.z);
    }
    return points;
}

void stdPointsToPcl(const StdPoints &points, pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud) {
    cloud->points.clear();
    cloud->points.reserve(points.size());
    for (const auto &p : points) {
        cloud->points.emplace_back(p[0], p[1], p[2]);
    }
    cloud->width = cloud->points.size();
    cloud->height = 1;
    cloud->is_dense = true;
}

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

void recordPointCloud(const std::vector<StereoPoint> &stereo_points,
                                             const std::string &filename) {
    auto curr_time = getCurrTime();
    std::stringstream file_name;
    std::filesystem::path dir(COLLIDE_RESULT_RECORDER_DIR);
    if (!std::filesystem::exists(dir)) {
        std::filesystem::create_directories(dir);
    }
    file_name << COLLIDE_RESULT_RECORDER_DIR;
    file_name << (curr_time->tm_year + 1900) << "-" << (curr_time->tm_mon + 1) << "-"
              << curr_time->tm_mday << "-" << curr_time->tm_hour << "-" << curr_time->tm_min << "-"
              << curr_time->tm_sec << "." << curr_time->tm_yday;
    std::string file_name_point_cloud = file_name.str() + "." + filename + ".txt";
    std::ofstream file(file_name_point_cloud);
    if (file.is_open()) {
        for (auto &point : stereo_points) {
            if (point.point[0] < 0) continue;  // NOTE(gxf):大白无效点云会设置为-100
            file << point.point[0] << " " << point.point[1] << " " << point.point[2] << std::endl;
        }
        file.close();
        LOG(INFO) << "Point cloud saved as TXT file: " << file_name_point_cloud;
    } else {
        LOG(WARNING) << "Error saving TXT file: ";
    }
}


int main()
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr output_point_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    std::string cfg_path = "/home/standard/project/经典数据集/sros/log/cfg.ini";
    std::string dev_cfg_path = "/home/standard/project/经典数据集/sros/log/dev_cfg.ini";
    std::string point_cloud_path = "/home/standard/project/经典数据集/sros/log/avoid_obs_2.0/2026-1-23-15-48-55.22.depth_camera_origin.txt";
    StdPoints filtered_stereo_points;
    std::vector<StereoPoint> stereo_points;


    ground_map_.reset(
        new GroundPlaneMap(ground_resolution, map_length, map_width, dimension, 0, mid_height_));
    high_coarse_map_.reset(
        new LayerCoarseMap(high_map_resolution, map_length, map_width, mid_height_, max_height_));
    low_coarse_map_.reset(
        new LayerCoarseMap(high_map_resolution, map_length, map_width, min_height_, mid_height_));
    

    // setHeightThresh
    float min_height = read_cfg(cfg_path,"obstacle.detect_min_height")/1000.0;
    float max_height = read_cfg(cfg_path,"obstacle.detect_max_height")/1000.0;
    min_height_ = min_height;
    max_height_ = max_height;
    high_coarse_map_->setHeightRange(min_height, max_height);
    low_coarse_map_->setHeightRange(min_height, max_height);

    // setMaxDistThresh
    float max_dist = read_cfg(cfg_path,"camera.detection_distance_max") / 1000.0;
    max_detect_dist_ = max_dist;
    if (max_detect_dist_ > map_length) {
        LOG(INFO) << "max_detect_dist_ is wrong! will use max dist:" << map_length;
        max_detect_dist_ = map_length;
    }

    // setCalibrationInfo
    Eigen::Quaternionf quat;
    float sensor_in_agv_roll = read_dev_cfg(dev_cfg_path,"避障相机","device.install_roll")*M_PI / 180.0 + read_cfg(cfg_path,"obstacle.calibrat_roll_offset_angle")*M_PI / 180.0;
    float sensor_in_agv_pitch = read_dev_cfg(dev_cfg_path,"避障相机","device.install_pitch")*M_PI / 180.0 + read_cfg(cfg_path,"obstacle.calibrat_pitch_offset_angle")*M_PI / 180.0;
    EulerToQuaternion(0.0, sensor_in_agv_roll,sensor_in_agv_pitch, quat);
    Eigen::Matrix3f calibration_matrix_f = quat.matrix();
    float install_height = read_dev_cfg(dev_cfg_path,"避障相机","device.install_z")/1000.0 + read_cfg(cfg_path,"obstacle.calibrat_offset_height")/1000.0;
    rotate_ = Eigen::Quaternionf(calibration_matrix_f);
    computeQuatWithoutYaw(rotate_, rotate_);
    install_height_ = install_height;


    // PCL转Standpoint
    loadTestPointCloudFromTXT(point_cloud_path,point_cloud);
    stereo_points.reserve(point_cloud->points.size());
    for (const auto &p : point_cloud->points) {
        StereoPoint pp;
        pp.point= Eigen::Vector3f(p.x,p.y,p.z);
        stereo_points.emplace_back(pp);
    }

    // stereo_points.clear();
    // StereoPoint temp_point;
    // temp_point.point = Eigen::Vector3f(0.94,0.46,-0.004);
    // stereo_points.emplace_back(temp_point);
    // recordPointCloud(stereo_points,"name");
    // return 0;


    computeObstaclePoints(stereo_points, 480, 640, filtered_stereo_points);
    
    // Standpoint 转PCL
    output_point_cloud->points.clear();
    output_point_cloud->points.reserve(points_for_display_.size());
    for (const auto &p : points_for_display_) {
        output_point_cloud->points.emplace_back(p[0], p[1], p[2]);
    }
    output_point_cloud->width = output_point_cloud->points.size();
    output_point_cloud->height = 1;
    output_point_cloud->is_dense = true;

    std::vector<RectangularCuboid> combine_RectangularCuboid;

    // 保存下来
    savePointCloudToTxt(output_point_cloud,"./output_result.txt");
    return 0;

    show_point_cloud(output_point_cloud,combine_RectangularCuboid);

    // 
    return 0;
}