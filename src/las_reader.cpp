#include "las_reader.h"
#include <pcl/io/pcd_io.h>
#include <iostream>
#include <cstdlib>

// 方法1：使用PDAL库直接读取（需要编译PDAL支持）
pcl::PointCloud<pcl::PointXYZ>::Ptr LasReader::readLasToPCL(const std::string& filename) {
    // 使用PDAL命令行工具转换
    std::string pcdFile = filename.substr(0, filename.find_last_of('.')) + ".pcd";
    if (convertLasToPcdUsingPDAL(filename, pcdFile)) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcdFile, *cloud) == -1) {
            std::cerr << "Error loading PCD file" << std::endl;
            return nullptr;
        }
        return cloud;
    }
    
    return nullptr;
}

bool LasReader::convertLasToPcdUsingPDAL(const std::string& lasFile, const std::string& pcdFile) {
    std::string command = "pdal translate " + lasFile + " " + pcdFile + " --writers.pcd.filename=" + pcdFile + " --writers.pcd.order=\"X=Float:3,Y=Float:3,Z=Float:3\"";
    int result = system(command.c_str());
    
    if (result != 0) {
        std::cerr << "PDAL conversion failed. Trying alternative method..." << std::endl;
        
        // 备选：使用las2pcd（如果可用）
        std::string altCommand = "las2pcd " + lasFile + " " + pcdFile;
        result = system(altCommand.c_str());
        
        if (result != 0) {
            std::cerr << "All conversion methods failed. Please install PDAL or las2pcd." << std::endl;
            return false;
        }
    }
    
    return true;
}

bool LasReader::saveToPCD(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, 
                          const std::string& filename) {
    return pcl::io::savePCDFileASCII(filename, *cloud) == 0;
}