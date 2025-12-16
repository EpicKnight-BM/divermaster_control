#ifndef PCL_POINTCLOUD_H
#define PCL_POINTCLOUD_H

// Forward declaration to avoid pulling Qt headers (QImage, QColor, etc.)
// into this public PCL header. Include "pointcloud_builder.h" in .cpp files.
namespace PointCloudBuilder { struct Point; }

#include <vector>
#include <memory>
#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>

namespace PCLPointCloud {

using PointCloudI = pcl::PointCloud<pcl::PointXYZI>;
using PointCloudIPtr = PointCloudI::Ptr;

// Convert lightweight PointCloudBuilder points into a PCL point cloud (Intensity).
PointCloudIPtr toPCL(const std::vector<PointCloudBuilder::Point>& src);

// Apply a voxel-grid filter to reduce point density. Returns a new filtered cloud.
PointCloudIPtr voxelFilter(const PointCloudIPtr& src, float leafSize);

// Write a PLY file to disk. Returns true on success.
bool writePLY(const PointCloudIPtr& cloud, const std::string& path, bool binary = true);

} // namespace PCLPointCloud

#endif // PCL_POINTCLOUD_H