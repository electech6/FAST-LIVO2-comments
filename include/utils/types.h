#ifndef TYPES_H
#define TYPES_H

/** PCL 点云/Eigen 向量别名及 IMU 预积分用的 6D 位姿缓存 Pose6D */

#include <Eigen/Eigen>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointXYZRGB PointTypeRGB;
typedef pcl::PointXYZRGBA PointTypeRGBA;
typedef pcl::PointCloud<PointType> PointCloudXYZI;
typedef std::vector<PointType, Eigen::aligned_allocator<PointType>> PointVector;
typedef pcl::PointCloud<PointTypeRGB> PointCloudXYZRGB;
typedef pcl::PointCloud<PointTypeRGBA> PointCloudXYZRGBA;

typedef Eigen::Vector2f V2F;
typedef Eigen::Vector2d V2D;
typedef Eigen::Vector3d V3D;
typedef Eigen::Matrix3d M3D;
typedef Eigen::Vector3f V3F;
typedef Eigen::Matrix3f M3F;

#define MD(a, b) Eigen::Matrix<double, (a), (b)>
#define VD(a) Eigen::Matrix<double, (a), 1>
#define MF(a, b) Eigen::Matrix<float, (a), (b)>
#define VF(a) Eigen::Matrix<float, (a), 1>

/** 一帧雷达时间窗内，与各 IMU 采样时刻对齐的预积分状态（用于去畸变） */
struct Pose6D
{
  double offset_time; // 相对首点雷达时刻的时间偏移
  double acc[3];      // 世界系下加速度（在雷达原点处表达的相关量，见 IMU_Processing）
  double gyr[3];      // 机体系角速度
  double vel[3];      // 世界系速度
  double pos[3];      // 世界系位置
  double rot[9];      // 世界系旋转（3×3 行主序）
};

#endif