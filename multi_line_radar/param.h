#ifndef SROS_STEREO_POINT_H
#define SROS_STEREO_POINT_H

struct RectangularCuboid {
    RectangularCuboid() = default;
    RectangularCuboid(Eigen::Vector3d center_point_para, double length_para, double width_para,
                      double height_para, double yaw,std::tuple<int,int,int> color_param) {
        center_point = center_point_para;
        length = length_para;
        width = width_para;
        height = height_para;
        normal_vector_x << cos(yaw), sin(yaw), 0;
        normal_vector_y << -sin(yaw), cos(yaw), 0;
        normal_vector_z << 0, 0, 1;
        color = color_param;
    }

    bool save_outside_point_flag = true;
    // 长方体中心在车体坐标系下坐标
    Eigen::Vector3d center_point = Eigen::Vector3d::Zero();

    Eigen::Vector3d normal_vector_x = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal_vector_y = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal_vector_z = Eigen::Vector3d::Zero();

    double length = 0;
    double width = 0;
    double height = 0;

    std::tuple<int, int, int> color = {255,0,0};

    bool operator==(const RectangularCuboid &other) const {
        return center_point.isApprox(other.center_point, 1e-6) &&
               normal_vector_x.isApprox(other.normal_vector_x, 1e-6) &&
               normal_vector_y.isApprox(other.normal_vector_y, 1e-6) &&
               normal_vector_z.isApprox(other.normal_vector_z, 1e-6) &&
               std::abs(length - other.length) < 1e-6 && std::abs(width - other.width) < 1e-6 &&
               std::abs(height - other.height) < 1e-6 &&
               save_outside_point_flag == other.save_outside_point_flag;
    }

    friend std::ostream &operator<<(std::ostream &out, const RectangularCuboid &cuboid) {
        out << "["
            << "center(" << cuboid.center_point[0] << "," << cuboid.center_point[1] << ","
            << cuboid.center_point[2] << ")"
            << " "
            << "normal_vector_x(" << cuboid.normal_vector_x[0] << "," << cuboid.normal_vector_x[1]
            << "," << cuboid.normal_vector_x[2] << ")"
            << " "
            << "normal_vector_y(" << cuboid.normal_vector_y[0] << "," << cuboid.normal_vector_y[1]
            << "," << cuboid.normal_vector_y[2] << ")"
            << " "
            << "normal_vector_z(" << cuboid.normal_vector_z[0] << "," << cuboid.normal_vector_z[1]
            << "," << cuboid.normal_vector_z[2] << ")"
            << " "
            << "length_width_height(" << cuboid.length << "," << cuboid.width << ","
            << cuboid.height << ")"
            << "]";
        return out;
    }
};

class RectangularCuboidPara {
 public:
    enum AsymmetricOffsetIndex {
        FORWARD_OFFSET = 0,
        BACKWARD_OFFSET = 1,
        LEFT_OFFSET = 2,
        RIGHT_OFFSET = 3
    };
    enum ModelType {
        CAR_MODEL = 0,
        RACK_MODEL = 1,
        EXTENDED_MODEL1 = 2,
    };
    double center_x = 0.0;
    double center_y = 0.0;
    double center_z = 0.0;
    double length = 0.0;
    double width = 0.0;
    double height = 0.0;
    double vehicle_relative_yaw = 0.0;
    bool need_handle_sync_rotate = false;
    ModelType model_type;
};

class ObstacleAvoidPara {
 public:
    RectangularCuboidPara left_fork_;     // 左叉臂
    RectangularCuboidPara rigtht_fork_;   // 右叉臂
    RectangularCuboidPara car_body_;      // 底盘 叉车车体
    RectangularCuboidPara rack_body_;     // 货架
    RectangularCuboidPara custom_model_;  // 自定义模型
    double backload_lifting_height = 0.05;            // 默认顶升5cm
    double rack_wheel_rotate_radius = 0;              // 万向轮直径用于外扩货架滤波
    double shelf_bottom_height = 0;                   // 货架底部净空高度
    bool enable_switch_carbody_avoid_model = 0;
    float nav_stop_distance;
    float nav_slow_distance;
    float nav_backward_stop_distance;
    float nav_backward_slow_distance;
    float nav_stop_left_width_offset = 0;   // 状态相关：同步旋转赋值为0，其他状态赋值；
    float nav_stop_right_width_offset = 0;  // 状态相关：同步旋转赋值为0，其他状态赋值；
    float nav_stop_forward_offset = 0;      // 状态相关：旋转状态下赋值，其他状态赋值为0；
    float nav_slow_width_offset;
    bool enable_change_avd_model = 0;  // 叉车载货模型变更
    float filter_rack_pose_offset;
    float filter_rack_yaw_offset;
    float filter_vehicle_length_offset;
    float filter_vehicle_width_offset;
};

struct ObstacleModelInfo {
    // 避障模型外轮廓包含增量
    float length = 0;
    float width = 0;
    float up_height = 2.0;
    float down_height = 0.05;
    // 避障模型增量
    float up_offset = 0;
    float down_offset = 0;
    float left_offset = 0;
    float right_offset = 0;
    float forward_offset = 0;
    float back_offset = 0;
    float rotate_offset = 0;
};

class Gstatus{
    public:
        std::string vechile_type;
        bool is_load;
        int jack_height_value_ = 0.1;
        int getRotateValueInRad = 0;
        ObstacleModelInfo obstacle_model_info;
};

struct StereoPoint {
    Eigen::Vector3f point;
    // TODO(EHL): 待添加 intensity 等
};

typedef std::vector<Eigen::Vector3f> StdPoints;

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

#endif


