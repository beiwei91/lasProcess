#include <iostream>
#include <memory>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "las_reader.h"
#include "registration.h"
#include "filtering.h"
#include "reconstruction.h"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cout << "Usage: " << argv[0] << " <input1.las> <input2.las> [output.ply]" << std::endl;
        return 1;
    }
    
    std::string inputFile1 = argv[1];
    std::string inputFile2 = argv[2];
    std::string outputFile = (argc > 3) ? argv[3] : "output.ply";
    
    std::cout << "Processing LAS files: " << inputFile1 << " and " << inputFile2 << std::endl;
    
    // 1. 读取两份LAS文件
    std::cout << "Step 1: Reading LAS files..." << std::endl;
    auto cloud1 = LasReader::readLasToPCL(inputFile1);
    auto cloud2 = LasReader::readLasToPCL(inputFile2);
    
    if (!cloud1 || cloud1->empty() || !cloud2 || cloud2->empty()) {
        std::cerr << "Failed to read LAS files or files are empty!" << std::endl;
        return 1;
    }
    std::cout << "Loaded " << cloud1->size() << " and " << cloud2->size() << " points respectively." << std::endl;
    
    // 2. 点云配准
    std::cout << "Step 2: Registering point clouds..." << std::endl;
    // 使用ICP算法配准，将cloud2对齐到cloud1
    auto cloud2_aligned = Registration::ICPRegistration(cloud2, cloud1, 200, 0.1f);
    if (!cloud2_aligned || cloud2_aligned->empty()) {
        std::cerr << "Failed to register point clouds!" << std::endl;
        return 1;
    }
    
    // 3. 合并点云
    std::cout << "Step 3: Merging point clouds..." << std::endl;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_merged(new pcl::PointCloud<pcl::PointXYZ>);
    *cloud_merged = *cloud1;  // 先复制第一份点云
    *cloud_merged += *cloud2_aligned;  // 合并配准后的第二份点云
    std::cout << "Merged total " << cloud_merged->size() << " points." << std::endl;
    
    // 4. 去噪
    std::cout << "Step 4: Filtering..." << std::endl;
    auto cloud_filtered = Filtering::statisticalOutlierRemoval(cloud_merged, 40, 0.8f);
    cloud_filtered = Filtering::radiusOutlierRemoval(cloud_filtered, 0.15f, 5);
    
    // 5. 下采样
    std::cout << "Step 5: Downsampling..." << std::endl;
    auto cloud_downsampled = Filtering::voxelGridDownsample(cloud_filtered, 0.05f);
    
    // 中间检查
    if (cloud_filtered->empty() || cloud_downsampled->empty()) {
        std::cerr << "Error: Processed cloud is empty!" << std::endl;
        return 1;
    }

    // 6. 曲面重建
    std::cout << "Step 6: Surface reconstruction..." << std::endl;
    auto mesh = Reconstruction::poissonReconstruction(cloud_downsampled, 6, 1.0f); 


    // 7. 保存结果
    std::cout << "Step 7: Saving mesh to " << outputFile << "..." << std::endl;
    if (Reconstruction::saveMesh(mesh, outputFile)) {
        std::cout << "Successfully saved mesh!" << std::endl;
    } else {
        std::cerr << "Failed to save mesh!" << std::endl;
        return 1;
    }
    
    std::cout << "Processing complete!" << std::endl;
    return 0;
}