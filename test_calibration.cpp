#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

struct EdgeInfo {
    int up_index = 0;                     // 上边沿的高度索引
    int down_index = 0;                   // 下边沿的高度索引
    int mid_index = 0;                    // 中心位置的索引
    int x = 0;                            // 投影到地面的X坐标
    int y = 0;                            // 投影到地面的Y坐标
    Eigen::Vector3f up_point{0, 0, 0};    // 上边沿高度索引对应的实际三维位置
    Eigen::Vector3f down_point{0, 0, 0};  // 下边沿高度索引对应的实际三维位置
};


struct ObjectInfo {
    std::vector<Eigen::Vector3f> points;   // 目标点云 m
    pcl::PointCloud<pcl::PointXYZ> cloud;  // 目标点云 m
    std::vector<EdgeInfo> contours;
    Eigen::Vector3f center;  // 物体中心位置
    Eigen::Vector3f norm;    // 物体中心朝向
    float object_length = 0;
    float object_width = 0;
    float object_height = 0;
    float left_pier_width = 0;    // 左墩宽 m
    float right_pier_width = 0;   // 右墩宽 m
    float middle_pier_width = 0;  // 中间墩宽 m
};
typedef std::vector<ObjectInfo> ObjectInfos;

ObjectInfo createHorizontalPlane(const Eigen::Vector3f& center, 
                                    float size = 0.5, 
                                    int num_points = 100) {
    ObjectInfo plane;
    plane.center = center;
    plane.norm = Eigen::Vector3f(0, 0, 1);  // 初始法向量向上
    
    // 在XY平面上生成均匀分布的点
    for (int i = 0; i < num_points; ++i) {
        float x = center.x() + (rand() % 100 - 50) / 100.0f * size;
        float y = center.y() + (rand() % 100 - 50) / 100.0f * size;
        float z = center.z() + (rand() % 10) / 1000.0f;  // 添加小噪声
        plane.points.emplace_back(x, y, z);
    }
    
    return plane;
}


// 辅助函数：生成竖直面点云（法向量平行于XY平面）
ObjectInfo createVerticalPlane(const Eigen::Vector3f& center, 
                                const Eigen::Vector3f& norm_direction,
                                float size = 0.5, 
                                int num_points = 100) {
    ObjectInfo plane;
    plane.center = center;
    plane.norm = norm_direction.normalized();
    
    // 计算垂直于法向量的两个方向
    Eigen::Vector3f up(0, 0, 1);
    Eigen::Vector3f tangent1 = norm_direction.cross(up).normalized();
    Eigen::Vector3f tangent2 = norm_direction.cross(tangent1).normalized();
    
    // 在垂直平面上生成点
    for (int i = 0; i < num_points; ++i) {
        float t1 = (rand() % 100 - 50) / 100.0f * size;
        float t2 = (rand() % 100 - 50) / 100.0f * size;
        Eigen::Vector3f point = center + t1 * tangent1 + t2 * tangent2;
        point += plane.norm * (rand() % 10) / 1000.0f;  // 添加小噪声
        plane.points.emplace_back(point);
    }
    
    return plane;
}


// 创建一个水平面（地面）和一个竖直面（墙面）
ObjectInfo horizontal_plane = createHorizontalPlane(Eigen::Vector3f(0.5, 0, 0));
ObjectInfo vertical_plane = createVerticalPlane(
    Eigen::Vector3f(1.0, 0, 0.25), 
    Eigen::Vector3f(1, 0, 0)  // 法向量指向X正方向
);

std::vector<ObjectInfo> plane_infos = {horizontal_plane, vertical_plane};
AxisInfo axis_info;

bool result = calibrator.computeAxisFromPlanes(plane_infos, axis_info);
