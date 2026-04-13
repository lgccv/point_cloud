#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

struct GridKey {
    int x;
    int y;
    int z;

    bool operator==(const GridKey &other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct GridKeyHash {
    size_t operator()(const GridKey &key) const {
        size_t h1 = std::hash<int>{}(key.x);
        size_t h2 = std::hash<int>{}(key.y);
        size_t h3 = std::hash<int>{}(key.z);
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

void filterSmallObstaclesByRadiusManualGrid(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_cloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr &output_cloud) {
    output_cloud->clear();
    if (!input_cloud || input_cloud->empty()) {
        return;
    }

    const float search_radius = 0.2f;
    const float radius_sq = search_radius * search_radius;
    const int min_neighbors = 20;
    const float cell_size = search_radius;

    std::unordered_map<GridKey, std::vector<int>, GridKeyHash> grid;
    grid.reserve(input_cloud->size());

    auto toGridKey = [cell_size](const pcl::PointXYZ &pt) {
        return GridKey{
            static_cast<int>(std::floor(pt.x / cell_size)),
            static_cast<int>(std::floor(pt.y / cell_size)),
            static_cast<int>(std::floor(pt.z / cell_size))
        };
    };

    for (int i = 0; i < static_cast<int>(input_cloud->size()); ++i) {
        grid[toGridKey(input_cloud->points[i])].push_back(i);
    }

    output_cloud->reserve(input_cloud->size());

    for (int i = 0; i < static_cast<int>(input_cloud->size()); ++i) {
        const auto &p = input_cloud->points[i];
        const GridKey center = toGridKey(p);

        int neighbor_count = 0;
        bool keep = false;

        for (int dx = -1; dx <= 1 && !keep; ++dx) {
            for (int dy = -1; dy <= 1 && !keep; ++dy) {
                for (int dz = -1; dz <= 1 && !keep; ++dz) {
                    GridKey key{center.x + dx, center.y + dy, center.z + dz};
                    auto it = grid.find(key);
                    if (it == grid.end()) {
                        continue;
                    }

                    for (int idx : it->second) {
                        if (idx == i) {
                            continue;
                        }

                        const auto &q = input_cloud->points[idx];
                        const float ddx = p.x - q.x;
                        const float ddy = p.y - q.y;
                        const float ddz = p.z - q.z;
                        const float dist_sq = ddx * ddx + ddy * ddy + ddz * ddz;

                        if (dist_sq <= radius_sq) {
                            ++neighbor_count;
                            if (neighbor_count >= min_neighbors) {
                                output_cloud->push_back(p);
                                keep = true;
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
}