#ifndef LAS_READER_H
#define LAS_READER_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>

class LasReader {
public:
    // 读取LAS文件并转换为PCL点云
    static pcl::PointCloud<pcl::PointXYZ>::Ptr readLasToPCL(const std::string& filename);
    
    // 保存点云为PCD格式
    static bool saveToPCD(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, 
                          const std::string& filename);
    
    // 使用PDAL命令行转换（备选方案）
    static bool convertLasToPcdUsingPDAL(const std::string& lasFile, 
                                         const std::string& pcdFile);
};

#endif // LAS_READER_H