#include "filtering.h"
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/bilateral.h> 

pcl::PointCloud<pcl::PointXYZ>::Ptr Filtering::statisticalOutlierRemoval(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    int mean_k, float stddev_mult) {
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(mean_k);
    sor.setStddevMulThresh(stddev_mult);
    sor.filter(*filtered);
    
    std::cout << "Statistical filtering removed " 
              << cloud->size() - filtered->size() << " points." << std::endl;
    
    return filtered;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr Filtering::radiusOutlierRemoval(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    float radius, int min_neighbors) {
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
    ror.setInputCloud(cloud);
    ror.setRadiusSearch(radius);
    ror.setMinNeighborsInRadius(min_neighbors);
    ror.filter(*filtered);
    
    return filtered;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr Filtering::voxelGridDownsample(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    float leaf_size) {
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    
    // --- 新增：自动计算 leaf_size 的逻辑 ---
    if (leaf_size <= 0.0f) { // 如果传入的参数 <=0，则启用自动计算
        if (cloud->empty()) {
            std::cerr << "Warning: Cannot compute bounds for empty cloud" << std::endl;
            leaf_size = 0.1f;
        } else {
            // 通过遍历点云直接计算边界
            float minX = std::numeric_limits<float>::max();
            float minY = std::numeric_limits<float>::max();
            float minZ = std::numeric_limits<float>::max();
            float maxX = -std::numeric_limits<float>::max();
            float maxY = -std::numeric_limits<float>::max();
            float maxZ = -std::numeric_limits<float>::max();
            
            for (const auto& point : *cloud) {
                if (point.x < minX) minX = point.x;
                if (point.y < minY) minY = point.y;
                if (point.z < minZ) minZ = point.z;
                if (point.x > maxX) maxX = point.x;
                if (point.y > maxY) maxY = point.y;
                if (point.z > maxZ) maxZ = point.z;
            }
            
            // 计算点云包围盒的最大边长
            float rangeX = maxX - minX;
            float rangeY = maxY - minY;
            float rangeZ = maxZ - minZ;
            float maxRange = std::max({rangeX, rangeY, rangeZ});
            if (maxRange < 1e-6) { // 接近0时使用默认值
                leaf_size = 0.05f; 
                std::cout << "Warning: Point cloud is too dense" << std::endl;
            } else {
                leaf_size = maxRange / 150.0f;
            }
            
            // 设置一个合理的范围限制
            leaf_size = std::max(0.05f, std::min(leaf_size, 1.5f));
            
            std::cout << "Auto-computed leaf size: " << leaf_size << " meters." << std::endl;
            std::cout << "PointCloud range: X [" << minX << ", " << maxX << "], "
                      << "Y [" << minY << ", " << maxY << "], "
                      << "Z [" << minZ << ", " << maxZ << "]" << std::endl;
            std::cout << "Range sizes: X=" << rangeX << "m, Y=" << rangeY << "m, Z=" << rangeZ << "m, Max=" << maxRange << "m" << std::endl;
        }
    }
    // --- 自动计算结束 ---
    
    pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
    voxel_grid.setInputCloud(cloud);
    voxel_grid.setLeafSize(leaf_size, leaf_size, leaf_size);
    voxel_grid.filter(*filtered);
    
    std::cout << "Downsampled from " << cloud->size() 
              << " to " << filtered->size() << " points." << std::endl;
    
    // 额外提示：如果下采样后点数减少不明显，可能是leaf_size仍然偏小
    if (filtered->size() > cloud->size() * 0.9f) {
        std::cout << "Warning: Downsampling had little effect (" 
                  << (100.0f * filtered->size() / cloud->size()) 
                  << "% remaining). Consider increasing leaf_size." << std::endl;
    }
    
    return filtered;
}