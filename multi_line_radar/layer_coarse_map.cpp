//
// Created by lfc on 2021/4/25.
// Modified by songjintao on 2023/07/06.
//
#include "layer_coarse_map.h"

LayerCoarseMap::LayerCoarseMap(const float resolution, const float length, const float width,
                               const float min_height, const float max_height)
    : resolution_(resolution), min_height_(min_height), max_height_(max_height) {
    length_ = roundf(length / resolution);
    width_ = roundf(width / resolution);
    map_.resize(length_ * width_);
    index_map_.resize(length_ * width_);
    center_x_offset_ = 0.0;
    center_y_offset_ = width / 2.0;
    clear();
}

void LayerCoarseMap::clear() {
    for (auto &map : map_) {
        map.clear();
    }
    for (auto &index : index_map_) {
        if (index.empty()) {
            index.resize(fine_times * fine_times);
        }
        for (auto &id : index) {
            id = -1;
        }
    }
}

void LayerCoarseMap::addPoint(float coord_x, float coord_y, Eigen::Vector3f &point) {
    int coord_x_int = coordX(coord_x);
    int coord_y_int = coordY(coord_y);
    if (inGrid(coord_x_int, coord_y_int)) {
        auto &indexes = mapIndex(coord_x_int, coord_y_int);
        int delta_step = fine_times - 1;
        int index_x = (int)roundf(((coord_x + center_x_offset_) / resolution_ - coord_x_int + 0.5) *
                                  delta_step) %
                      fine_times;
        int index_y = (int)roundf(((coord_y + center_y_offset_) / resolution_ - coord_y_int + 0.5) *
                                  delta_step) %
                      fine_times;
        auto &curr_index = indexes[index_y * fine_times + index_y];
        if (curr_index >= 0) {
            auto &curr_point = index(coord_x_int, coord_y_int)[curr_index];
            curr_point = curr_point[2] >= point[2] ? curr_point : point;
        } else {
            curr_index = index(coord_x_int, coord_y_int).size();
            index(coord_x_int, coord_y_int).push_back(point);
        }
    }
}
