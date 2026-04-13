#include <iostream>
#include <glog/logging.h>
#include <string>
#include <Eigen/Dense>
#include "../pcl_helper.h"
#include "param.h"
#include <pcl/visualization/pcl_visualizer.h>

// 生成ranges
typedef std::vector<Eigen::Vector3f> StdPoints;

struct FixedAreaFiltrationRange {
    // 基于base的固定区域
    std::vector<RectangularCuboid> fixedarea_filtration_range;
    // 基于地图的固定区域
    std::vector<RectangularCuboid> fixedarea_filtration_range_map;
};

struct SensorExtrinsic {
    float x = 0.0;
    float y = 0.0;
    float z = 0.0;
    float roll = 0.0;
    float pitch = 0.0;
    float yaw = 0.0;

    Eigen::Quaternionf sensor_in_agv_quat;
    Eigen::Vector3f sensor_in_agv_t;
};

struct SpaceRange3DS {
    std::vector<RectangularCuboid> car_body_filt_model;  // 车体滤除区，包括底盘和上桩
    std::vector<RectangularCuboid> fork_filt_model;  // 叉臂滤除区，包括左叉臂和右叉臂
    std::vector<RectangularCuboid> rack_filt_model;  // 货架体滤除区，货架除货架腿以外的区域
    std::vector<RectangularCuboid> rack_leg_filt_model;  // 货架腿滤除区
    std::vector<RectangularCuboid> semantics_object_model_map;  // 基于地图的固定区域滤除（依赖于感知识别下发）
};

SensorExtrinsic sensor_in_agv_tf_;

void transformPointsToRobot(const StdPoints &input_points,StdPoints &output_points) {
    // NOTE(gxf):sensor到base的坐标转换分为两步：
    // NOTE(gxf):第一步用到（roll/pitch/z）去除地面，第二步用（yaw/x/y）；
    Eigen::Affine2d stereo_tf;
    stereo_tf = Eigen::Translation2d(sensor_in_agv_tf_.x, sensor_in_agv_tf_.y);

    output_points.clear();
    output_points.reserve(input_points.size());
    for (auto &point : input_points) {
        auto base_point = stereo_tf * Eigen::Vector2d(point[0], point[1]);
        output_points.push_back(Eigen::Vector3f(base_point[0], base_point[1], point[2]));
    }
}

void filterRange(const RectangularCuboid &range, StdPoints &oba_points) {
    // 自定义区域滤波

    const double length_abs = std::abs(range.length) / 2;
    const double weight_abs = std::abs(range.width) / 2;
    const double height_abs = std::abs(range.height) / 2;

    StdPoints node_points;
    node_points.reserve(oba_points.size());

#pragma omp parallel for
    // 自定义区域滤波
    for (int i = 0; i < oba_points.size(); ++i) {
        const auto &point = oba_points[i];
        Eigen::Vector3d vec_cp = point.cast<double>() - range.center_point;
        double x_w = range.normal_vector_x.transpose() * vec_cp;
        double y_w = range.normal_vector_y.transpose() * vec_cp;
        double z_w = range.normal_vector_z.transpose() * vec_cp;

        bool x_outside = std::abs(x_w) > length_abs;
        bool y_outside = std::abs(y_w) > weight_abs;
        bool z_outside = std::abs(z_w) > height_abs;

        if ((x_outside || y_outside || z_outside) != range.save_outside_point_flag) {
            continue;
        }

// Use critical section to safely access node_points
#pragma omp critical
        node_points.emplace_back(point);
    }

    oba_points = std::move(node_points);
}

// TODO(gxf): 组合框策略
void filterRanges(const std::vector<RectangularCuboid> &ranges, StdPoints &oba_points) {
    for (const auto &range : ranges) {
        filterRange(range, oba_points);
    }
}


bool processPoints(const StdPoints &origin_points,
                                          const SpaceRange3DS &ranges,
                                          const FixedAreaFiltrationRange &fixedarea_range,
                                          StdPoints &output_points, bool flag_filter_rack) {
    // transform point to std AGV coor
    StdPoints base_robots_points;
    transformPointsToRobot(origin_points, base_robots_points);

    // 滤除车体
    if (ranges.car_body_filt_model.size() > 0) {
        filterRanges(ranges.car_body_filt_model, base_robots_points);
    }

    // 滤除叉臂
    if (ranges.fork_filt_model.size() > 0) {
        filterRanges(ranges.fork_filt_model, base_robots_points);
    }

    // 滤除货架腿
    // NOTE(gxf):由于误差，没有滤除干净，避障控制实际未发；
    if (ranges.rack_leg_filt_model.size() > 0) {
        filterRanges(ranges.rack_leg_filt_model, base_robots_points);
    }

    // 滤除货架
    if (ranges.rack_filt_model.size() > 0 && flag_filter_rack) {
        filterRanges(ranges.rack_filt_model, base_robots_points);
    }

    // 固定区域滤波
    if (fixedarea_range.fixedarea_filtration_range.size() > 0) {
        filterRanges(fixedarea_range.fixedarea_filtration_range, base_robots_points);
    }

    output_points.swap(base_robots_points);
    return true;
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

StdPoints pcl_to_std(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_point)
{
    StdPoints   std_points;
    std_points.reserve(cloud_point->points.size());
    for (auto& point:cloud_point->points)
        std_points.push_back(Eigen::Vector3f(point.x,point.y,point.z));
    return std_points;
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

int main()
{
    // 点云数据
    pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    // 读取参数文件
    std::string cfg_path = "/home/standard/桌面/新建文件夹/复现数据/sros/log/cfg.ini";
    std::string dev_cfg_path = "/home/standard/桌面/新建文件夹/复现数据/sros/log/dev_cfg.ini";
    std::string point_cloud_path = "/home/standard/桌面/新建文件夹/复现数据/sros/log/avoid_obs_2.0/2026-1-31-11-33-14.30.point_filter_height.txt";
    Gstatus g_state;

    // 设置小车状态
    g_state.vechile_type = "O";
    g_state.is_load = false;
    g_state.getRotateValueInRad = 0;


    // 过滤区间  min_height-----max_height

    // 满载条件下：  避障模型最低高度 ----- 检测最大高度
    // 空载条件下:  避障模型最低高度 ----- min(检测最大高度,避障模型最高高度[])
    float min_height_ = read_cfg(cfg_path,"obstacle.detect_min_height") / 1000.0 + read_cfg(cfg_path,"nav.detect_low_offset");
    if (min_height_ < 0.0)
    {
        min_height_ = 0.0;
    }
    g_state.obstacle_model_info.down_height = min_height_;
    float min_height = g_state.obstacle_model_info.down_height;
    float max_height = read_cfg(cfg_path,"obstacle.detect_max_height") / 1000.0;
    double max_obstacle_height = read_cfg(cfg_path,"obstacle.detect_max_height") / 1000.0;
    float max_height_ = max_obstacle_height;
    g_state.obstacle_model_info.up_height = max_height_;
    float car_height = g_state.obstacle_model_info.up_height;
    bool enable_detect_height_range_on_load = read_cfg(cfg_path,"obstacle.enable_expand_detect_height_range_on_load");
    if (!(g_state.is_load  && enable_detect_height_range_on_load)) {
        max_height = max_height < car_height ? max_height : car_height;
    }

    // 开始做避障参数
    ObstacleAvoidPara oba_avoid_para;
    oba_avoid_para.car_body_.height = read_dev_cfg(dev_cfg_path,"底盘","chassis.body.vehicle_height");
    oba_avoid_para.car_body_.center_z = oba_avoid_para.car_body_.height / 2;

    oba_avoid_para.car_body_.length = read_dev_cfg(dev_cfg_path,"底盘","chassis.body.vehicle_length");
    oba_avoid_para.car_body_.length += 0;
    oba_avoid_para.car_body_.width = read_dev_cfg(dev_cfg_path,"底盘","chassis.body.vehicle_width");
    oba_avoid_para.car_body_.width += 0;

    oba_avoid_para.filter_vehicle_length_offset = read_cfg(cfg_path,"obstacle.filter_vehicle_length_offset");
    oba_avoid_para.filter_vehicle_width_offset = read_cfg(cfg_path,"obstacle.filter_vehicle_width_offset");

    // 在空载状态下的processPonints;
    // 1.car_body_filt_model -- 将底盘本身的点过滤掉
    std::vector<RectangularCuboid> car_body_filt_model;
    double car_body_center_x = oba_avoid_para.car_body_.center_x;
    double car_body_center_y = 0;
    double car_body_center_z = oba_avoid_para.car_body_.center_z;
    double car_body_filter_length =oba_avoid_para.car_body_.length + oba_avoid_para.filter_vehicle_length_offset;
    double car_body_filter_width = oba_avoid_para.car_body_.width + oba_avoid_para.filter_vehicle_width_offset;
    double car_body_filter_height = oba_avoid_para.car_body_.height;
    car_body_filt_model.push_back(RectangularCuboid(
        Eigen::Vector3d(car_body_center_x, car_body_center_y, car_body_center_z),
        car_body_filter_length, car_body_filter_width, car_body_filter_height, 0,{255,0,0}));

    LOG(INFO) << "car_body_filt_modle:" << "car_body_center_x:" << car_body_center_x << "car_body_center_y:" << car_body_center_y << "car_body_center_z:" << car_body_center_z; 
    LOG(INFO) << "car_body_filt_modle:" << "car_body_filter_length:" << car_body_filter_length << "car_body_filter_width:" << car_body_filter_width << "car_body_filter_height:" << car_body_filter_height; 

    for (auto ran : car_body_filt_model){
        LOG(INFO) << "car_body_filt_model:" << ran;
    }

    std::vector<RectangularCuboid> fork_filt_model;

    // 3、rack_leg_filt_model--- 垃圾代码
    std::vector<RectangularCuboid> rack_leg_filt_model;

    // 4、rack_filt_model -- 在满载的状态下,在货架的的包络空间下的点全部滤除
    std::vector<RectangularCuboid> rack_filt_model;
    oba_avoid_para.filter_rack_pose_offset = read_cfg(cfg_path,"obstacle.filter_rack_pose_offset");
    oba_avoid_para.filter_rack_yaw_offset = read_cfg(cfg_path,"obstacle.filter_rack_yaw_offset");
    oba_avoid_para.rack_wheel_rotate_radius = read_cfg(cfg_path,"rack.rack_wheel_rotate_radius") / 1000.0;

    if (g_state.is_load){
        oba_avoid_para.rack_body_.height = read_cfg(cfg_path,"rack.max_contour_height")/1000.0 - 
                                           read_cfg(cfg_path,"rack.leg_length")/1000.0 + 
                                           oba_avoid_para.car_body_.height + g_state.jack_height_value_ / 1000.0 +
                                           read_dev_cfg(dev_cfg_path,"底盘","chassis.lifting_board.vehicle_height");
        // 货架中心
        oba_avoid_para.rack_body_.center_z = oba_avoid_para.car_body_.height +
                                            oba_avoid_para.rack_body_.height / 2 +
                                            oba_avoid_para.backload_lifting_height;

        oba_avoid_para.rack_body_.length = read_cfg(cfg_path,"rack.max_contour_length")/1000.0;
        oba_avoid_para.rack_body_.width = read_cfg(cfg_path,"rack.max_contour_width")/1000.0;
    } else {
        oba_avoid_para.rack_body_.height = read_dev_cfg(dev_cfg_path,"底盘","chassis.lifting_board.vehicle_height") +
                                           oba_avoid_para.car_body_.height;
        oba_avoid_para.rack_body_.center_z = oba_avoid_para.rack_body_.height;

        oba_avoid_para.rack_body_.length = read_dev_cfg(dev_cfg_path,"底盘","chassis.lifting_board.vehicle_length");
        oba_avoid_para.rack_body_.width = read_dev_cfg(dev_cfg_path,"底盘","chassis.lifting_board.vehicle_width");
    }

    LOG(INFO) << "oba_avoid_para.rack_body_.height" << oba_avoid_para.rack_body_.height;
    LOG(INFO) << "oba_avoid_para.rack_body_.center_z" << oba_avoid_para.rack_body_.center_z;
    LOG(INFO) << "oba_avoid_para.rack_body_.length" << oba_avoid_para.rack_body_.length;
    LOG(INFO) << "oba_avoid_para.rack_body_.width" << oba_avoid_para.rack_body_.width;


    if (g_state.vechile_type == "O" && g_state.is_load){
        double rack_yaw_error = oba_avoid_para.filter_rack_yaw_offset / 180 * M_PI;
        double rack_pos_error = oba_avoid_para.filter_rack_pose_offset;
        for (int i = -2; i <= 2; i++) {
            rack_filt_model.push_back(RectangularCuboid(
                Eigen::Vector3d(oba_avoid_para.rack_body_.center_x,
                                oba_avoid_para.rack_body_.center_y,
                                oba_avoid_para.rack_body_.center_z),
                // 过滤的货架模型只给深度相机用，深度相机不做货架腿特征识别，因此只要发货架腿的位置和尺寸过去会与实际的误差很大，这里让深度相机直接过滤掉整块包含货架和货架腿的区域
                oba_avoid_para.rack_body_.length + oba_avoid_para.rack_wheel_rotate_radius +
                    rack_pos_error,
                oba_avoid_para.rack_body_.width + oba_avoid_para.rack_wheel_rotate_radius +
                    rack_pos_error,
                oba_avoid_para.rack_body_.center_z * 2,
                g_state.getRotateValueInRad + rack_yaw_error / 2 * i,{0,255,255}));
        }
    }

    for (auto ran : rack_filt_model){
        LOG(INFO) << "rack_filt_model:" << ran;
    }

    // 组合RectangularCuboid
    std::vector<RectangularCuboid> combine_RectangularCuboid;
    combine_RectangularCuboid.insert(combine_RectangularCuboid.end(), car_body_filt_model.begin(), car_body_filt_model.end());
    combine_RectangularCuboid.insert(combine_RectangularCuboid.end(), fork_filt_model.begin(), fork_filt_model.end());
    combine_RectangularCuboid.insert(combine_RectangularCuboid.end(), rack_leg_filt_model.begin(), rack_leg_filt_model.end());
    combine_RectangularCuboid.insert(combine_RectangularCuboid.end(), rack_filt_model.begin(), rack_filt_model.end());
    
    LOG(INFO) << "combine_RectangularCuboid size: " << combine_RectangularCuboid.size();
    for (auto ran : combine_RectangularCuboid) {
        LOG(INFO) << "combine_RectangularCuboid: " << ran;
    }

    // 结果展示
    loadTestPointCloudFromTXT(point_cloud_path,point_cloud);
    show_point_cloud(point_cloud,combine_RectangularCuboid);
    return 0;
}