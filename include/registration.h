// registration.h
#ifndef REGISTRATION_H
#define REGISTRATION_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class Registration {
public:
    static pcl::PointCloud<pcl::PointXYZ>::Ptr ICPRegistration(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& source,
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& target,
        int max_iterations = 100,
        float max_correspondence_distance = 0.05f);
};

#endif // REGISTRATION_H