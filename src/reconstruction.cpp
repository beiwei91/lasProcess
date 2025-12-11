#include "reconstruction.h"
#include <pcl/features/normal_3d.h>
#include <pcl/surface/gp3.h>
#include <pcl/surface/poisson.h>
#include <pcl/io/vtk_lib_io.h>

pcl::PolygonMesh Reconstruction::poissonReconstruction(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    int depth, float point_weight) {
    
    pcl::PolygonMesh mesh;
    
    // 估计法线
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
    
    ne.setInputCloud(cloud);
    ne.setSearchMethod(tree);
    ne.setKSearch(30);
    // ne.setViewPoint(0, 0, 0); 
    ne.setViewPoint(std::numeric_limits<float>::max(), 
                std::numeric_limits<float>::max(), 
                std::numeric_limits<float>::max()); // 远点作为视点，统一法线方向
    ne.compute(*normals);
    
    // 合并点云和法线
    pcl::PointCloud<pcl::PointNormal>::Ptr cloud_with_normals(new pcl::PointCloud<pcl::PointNormal>);
    cloud_with_normals->points.resize(cloud->size());
    for (size_t i = 0; i < cloud->points.size(); ++i) {
        cloud_with_normals->points[i].x = cloud->points[i].x;
        cloud_with_normals->points[i].y = cloud->points[i].y;
        cloud_with_normals->points[i].z = cloud->points[i].z;
        if (normals->size() != cloud->size()) {
            std::cerr << "Error: Normals size does not match cloud size!" << std::endl;
            return pcl::PolygonMesh(); // 返回空网格
        }
        if (i < normals->points.size()) {
            cloud_with_normals->points[i].normal_x = normals->points[i].normal_x;
            cloud_with_normals->points[i].normal_y = normals->points[i].normal_y;
            cloud_with_normals->points[i].normal_z = normals->points[i].normal_z;
        }
    }
    
    // 创建搜索树
    pcl::search::KdTree<pcl::PointNormal>::Ptr tree2(new pcl::search::KdTree<pcl::PointNormal>);
    tree2->setInputCloud(cloud_with_normals);
    
    // 泊松重建
    pcl::Poisson<pcl::PointNormal> pn;
    pn.setConfidence(true);        // 启用置信度，过滤低置信度面片（建筑边缘）
    pn.setDegree(1);               // 降为1次多项式（默认2次，减少曲面拟合）
    pn.setDepth(6);                // 深度8-9（建筑需要更高分辨率保留细节）
    pn.setPointWeight(2.0f);
    pn.setSolverDivide(8);         // 求解器精度（与depth匹配）
    pn.setIsoDivide(8);            // 等值面提取精度
    pn.setManifold(false);         // 关闭流形约束（建筑不是闭合曲面）
    pn.setOutputPolygons(true);    
    pn.setSamplesPerNode(16.0f);    // 提高节点采样数（建筑点云密度高）
    pn.setInputCloud(cloud_with_normals);
    pn.performReconstruction(mesh);

    // 检验
    std::cout << "[DEBUG] Poisson reconstruction generated " << mesh.polygons.size() << " polygons." << std::endl;
    
    return mesh;
}

pcl::PolygonMesh Reconstruction::greedyProjectionTriangulation(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    float search_radius, float mu, int max_nearest_neighbors) {
    
    pcl::PolygonMesh triangles;
    
    // 估计法线
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
    
    ne.setInputCloud(cloud);
    ne.setSearchMethod(tree);
    ne.setKSearch(20);
    ne.compute(*normals);
    
    // 合并点云和法线
    pcl::PointCloud<pcl::PointNormal>::Ptr cloud_with_normals(
        new pcl::PointCloud<pcl::PointNormal>);
    pcl::concatenateFields(*cloud, *normals, *cloud_with_normals);
    
    // 创建搜索树
    pcl::search::KdTree<pcl::PointNormal>::Ptr tree2(
        new pcl::search::KdTree<pcl::PointNormal>);
    tree2->setInputCloud(cloud_with_normals);
    
    // 贪婪投影三角化
    pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp3;
    gp3.setSearchRadius(search_radius);
    gp3.setMu(mu);
    gp3.setMaximumNearestNeighbors(max_nearest_neighbors);
    gp3.setMaximumSurfaceAngle(M_PI / 4); // 45度
    gp3.setMinimumAngle(M_PI / 18); // 10度
    gp3.setMaximumAngle(2 * M_PI / 3); // 120度
    gp3.setNormalConsistency(false);
    
    gp3.setInputCloud(cloud_with_normals);
    gp3.setSearchMethod(tree2);
    gp3.reconstruct(triangles);
    
    return triangles;
}

bool Reconstruction::saveMesh(const pcl::PolygonMesh& mesh, const std::string& filename) {
    std::cout << "[DEBUG] Entering saveMesh function." << std::endl;
    std::cout << "[DEBUG] Target file: " << filename << std::endl;
    std::cout << "[DEBUG] Mesh contains: " << mesh.polygons.size() << " polygons and "
              << mesh.cloud.width * mesh.cloud.height << " vertices." << std::endl;

    // 1. 检查网格是否为空（这似乎不是问题，因为polygons>0）
    if (mesh.polygons.empty()) {
        std::cerr << "[ERROR] Mesh has zero polygons. Nothing to save." << std::endl;
        return false;
    }
    if (mesh.cloud.data.empty()) {
        std::cerr << "[ERROR] Mesh cloud data is empty." << std::endl;
        return false;
    }

    // 2. 检查并创建输出目录（备用方案）
    std::string directory = filename.substr(0, filename.find_last_of("/\\"));
    if (!directory.empty()) {
        // 使用系统命令创建目录，这是一种通用方法
        std::string command = "mkdir -p \"" + directory + "\"";
        int result = system(command.c_str());
        if (result == 0) {
            std::cout << "[DEBUG] Ensured directory exists: " << directory << std::endl;
        } else {
            std::cerr << "[WARNING] Could not create directory: " << directory << std::endl;
        }
    }

    // 3. 尝试保存，并捕获任何异常
    try {
        std::cout << "[DEBUG] Attempting to save mesh using pcl::io::savePolygonFile..." << std::endl;
        // 使用PCL 1.14中通用的保存函数，它会根据文件扩展名自动选择格式
        if (pcl::io::savePolygonFile(filename, mesh)) {
            std::cout << "[SUCCESS] Mesh successfully saved to: " << filename << std::endl;
            return true;
        } else {
            std::cerr << "[ERROR] pcl::io::savePolygonFile returned false (unknown error)." << std::endl;
            return false;
        }
    } catch (const std::exception& e) {
        std::cerr << "[EXCEPTION] Caught exception during save: " << e.what() << std::endl;
        return false;
    }
}
