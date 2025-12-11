#include "registration.h"
#include <pcl/registration/icp.h>
#include <pcl/filters/voxel_grid.h>

pcl::PointCloud<pcl::PointXYZ>::Ptr Registration::ICPRegistration(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& source,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& target,
    int max_iterations, float max_correspondence_distance) {
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZ>);
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr source_downsampled(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr target_downsampled(new pcl::PointCloud<pcl::PointXYZ>);
    
    pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
    voxel_grid.setLeafSize(0.05f, 0.05f, 0.05f);
    
    voxel_grid.setInputCloud(source);
    voxel_grid.filter(*source_downsampled);
    
    voxel_grid.setInputCloud(target);
    voxel_grid.filter(*target_downsampled);
    
    // ICP配准
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(source_downsampled);
    icp.setInputTarget(target_downsampled);
    icp.setMaximumIterations(max_iterations);
    icp.setMaxCorrespondenceDistance(max_correspondence_distance);
    icp.setTransformationEpsilon(1e-8);
    icp.setEuclideanFitnessEpsilon(0.001);
    
    icp.align(*aligned);
    
    std::cout << "ICP has converged: " << icp.hasConverged() 
              << " score: " << icp.getFitnessScore() << std::endl;
    
    // 应用变换到原始点云
    pcl::transformPointCloud(*source, *aligned, icp.getFinalTransformation());
    
    return aligned;
}