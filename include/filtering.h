// filtering.h
#ifndef FILTERING_H
#define FILTERING_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class Filtering {
public:
    // 统计滤波
    static pcl::PointCloud<pcl::PointXYZ>::Ptr statisticalOutlierRemoval(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        int mean_k = 50,
        float stddev_mult = 1.0f);
    
    // 半径滤波
    static pcl::PointCloud<pcl::PointXYZ>::Ptr radiusOutlierRemoval(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        float radius = 0.05f,
        int min_neighbors = 5);
    
    // 体素网格下采样
    static pcl::PointCloud<pcl::PointXYZ>::Ptr voxelGridDownsample(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        float leaf_size = 0.01f);
};

#endif // FILTERING_H