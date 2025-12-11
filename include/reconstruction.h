// reconstruction.h
#ifndef RECONSTRUCTION_H
#define RECONSTRUCTION_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/PolygonMesh.h>
#include <pcl/common/io.h>

#include <string>

class Reconstruction {
public:
    // 泊松重建
    static pcl::PolygonMesh poissonReconstruction(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        int depth = 8,
        float point_weight = 4.0f);
    
    // 贪婪投影三角化
    static pcl::PolygonMesh greedyProjectionTriangulation(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        float search_radius = 0.025f,
        float mu = 2.5f,
        int max_nearest_neighbors = 100);
    
    // 保存网格
    static bool saveMesh(const pcl::PolygonMesh& mesh, const std::string& filename);
    
};

#endif // RECONSTRUCTION_H