//
// Created by lfc on 2021/4/25.
// Modified by songjintao on 2023/07/06.
//
#ifndef MODULES_POINT_CLOUD_PROCESS_ALGORITHM_LAYER_COARSE_MAP_H_
#define MODULES_POINT_CLOUD_PROCESS_ALGORITHM_LAYER_COARSE_MAP_H_

#include <Eigen/Dense>
#include <vector>

class LayerCoarseMap {
 public:
    LayerCoarseMap(const float resolution, const float length, const float width,
                   const float min_height, const float max_height);

    void clear();

    inline int length() const { return length_; }

    inline int width() const { return width_; }

    inline bool inMap(float coord_x, float coord_y) {
        return inGrid(coordX(coord_x), coordY(coord_y));
    }

    inline bool inHeight(const float height) const {
        return height >= min_height_ && height <= max_height_;
    }

    inline void setHeightRange(const float min_height, const float max_height) {
        min_height_ = min_height;
        max_height_ = max_height;
    }

    inline bool inGrid(const int x, const int y) const {
        return x >= 0 && x < length_ && y >= 0 && y < width_;
    }

    inline int coordX(const float coord_x) const {
        return (int)roundf((coord_x + center_x_offset_) / resolution_);
    }

    inline int coordY(const float coord_y) const {
        return (int)roundf((coord_y + center_y_offset_) / resolution_);
    }

    void addPoint(float coord_x, float coord_y, Eigen::Vector3f &point);

    inline std::vector<Eigen::Vector3f> &index(int x, int y) { return map_[length_ * y + x]; }

 private:
    std::vector<int> &mapIndex(int x, int y) { return index_map_[length_ * y + x]; }

    const int fine_times = 6;
    int length_, width_;
    float center_x_offset_, center_y_offset_;
    float resolution_;
    float min_height_;
    float max_height_;
    std::vector<std::vector<Eigen::Vector3f>> map_;
    std::vector<std::vector<int>> index_map_;
};

#endif  // MODULES_POINT_CLOUD_PROCESS_ALGORITHM_LAYER_COARSE_MAP_H_
