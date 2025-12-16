#include "pcl_pointcloud.h"
#include "pointcloud_builder.h"
#include <cstdint>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <iostream>

using namespace PCLPointCloud;

PointCloudIPtr PCLPointCloud::toPCL(const std::vector<PointCloudBuilder::Point>& src)
{
    PointCloudIPtr cloud(new PointCloudI());
    cloud->height = 1;
    cloud->width = static_cast<uint32_t>(src.size());
    cloud->is_dense = false;
    cloud->points.reserve(src.size());

    for (const auto &p : src) {
        pcl::PointXYZI pt;
        pt.x = p.x;
        pt.y = p.y;
        pt.z = p.z;
        pt.intensity = p.intensity;
        cloud->points.push_back(pt);
    }

    return cloud;
}

PointCloudIPtr PCLPointCloud::voxelFilter(const PointCloudIPtr& src, float leafSize)
{
    if (!src) return PointCloudIPtr(new PointCloudI());
    if (leafSize <= 0.0f) return src;

    pcl::VoxelGrid<pcl::PointXYZI> vg;
    PointCloudIPtr filtered(new PointCloudI());
    vg.setInputCloud(src);
    vg.setLeafSize(leafSize, leafSize, leafSize);
    vg.filter(*filtered);
    return filtered;
}

bool PCLPointCloud::writePLY(const PointCloudIPtr& cloud, const std::string& path, bool binary)
{
    if (!cloud) return false;
    int res = 0;
    try {
        if (binary) {
            res = pcl::io::savePLYFileBinary(path, *cloud);
        } else {
            res = pcl::io::savePLYFileASCII(path, *cloud);
        }
    } catch (const std::exception &ex) {
        std::cerr << "writePLY exception: " << ex.what() << std::endl;
        return false;
    }
    if (res == 0) return true;
    std::cerr << "pcl::io::savePLYFile returned " << res << std::endl;
    return false;
}