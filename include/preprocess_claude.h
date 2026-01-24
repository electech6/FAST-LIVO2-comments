/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

/**
 * @file preprocess_new.h
 * @brief 点云预处理模块头文件（重构版） / Point Cloud Preprocessing Module Header (Refactored)
 *
 * 重构改进 / Refactoring Improvements:
 * - 使用描述性成员变量名 / Descriptive member variable names
 * - 添加详细的Doxygen注释 / Added detailed Doxygen comments
 * - 保持完全的接口兼容性 / Maintains full interface compatibility
 */

#ifndef PREPROCESS_NEW_H_
#define PREPROCESS_NEW_H_

#include "common_lib.h"
#include <livox_ros_driver/CustomMsg.h>
#include <pcl_conversions/pcl_conversions.h>

using namespace std;

// 宏定义：判断数值是否有效,用于判断某些非法值
#define IS_VALID(a) ((abs(a) > 1e8) ? true : false)

// ============================================================================
// Enumerations / 枚举类型
// ============================================================================

/**
 * @brief 激光雷达点的特征类型枚举 / LiDAR Point Feature Type Enumeration
 */
enum LiDARFeature
{
  Nor,        // 0: 普通点 / Normal point
  Poss_Plane, // 1: 可能的平面点 / Possible planar point
  Real_Plane, // 2: 确定的平面点 / Confirmed planar point
  Edge_Jump,  // 3: 跳变边缘点（深度发生剧烈变化的地方，如遮挡边缘）/ Edge jump point (depth discontinuity, e.g., occlusion edge)
  Edge_Plane, // 4: 平面边缘点（平面上的边缘）/ Plane edge point (edge on a plane)
  Wire,       // 5: 细线（如电线）/ Wire (e.g., power line)
  ZeroPoint   // 6: 零点（无效点）/ Zero point (invalid point)
};

/**
 * @brief 相邻点方向枚举 / Neighboring Point Direction Enumeration
 */
enum Surround
{
  Prev, // 前一个点 / Previous point
  Next  // 后一个点 / Next point
};

/**
 * @brief 边缘跳变类型枚举 / Edge Jump Type Enumeration
 */
enum E_jump
{
  Nr_nor,   // 正常 / Normal
  Nr_zero,  // 零跳变（遮挡边缘）/ Zero jump (occlusion edge)
  Nr_180,   // 180度跳变（背面）/ 180-degree jump (backside)
  Nr_inf,   // 无穷远跳变（深度突变）/ Infinity jump (depth discontinuity)
  Nr_blind  // 盲区 / Blind zone
};

// ============================================================================
// Data Structures / 数据结构
// ============================================================================

/**
 * @brief 点云特征信息结构体 / Point Cloud Feature Information Structure
 *
 * 在特征提取过程中存储每个点的几何属性和分类信息
 * Stores geometric properties and classification information for each point during feature extraction
 */
struct orgtype
{
  double range;      ///< xy平面距离（的平方，AVIA）或其他距离值 / xy-plane distance (squared for AVIA) or other distance value
  double dista;      ///< 与相邻点的距离（平方）/ Distance to neighbor (squared)
  double angle[2];   ///< 与前后点的夹角余弦值 [Prev, Next] / Cosine of angles with neighboring points [Prev, Next]
  double intersect;  ///< 前后向量的交叉角度余弦值 / Cosine of intersection angle between prev and next vectors
  E_jump edj[2];     ///< 前后方向的边缘跳变类型 [Prev, Next] / Edge jump types [Prev, Next]
  LiDARFeature ftype; ///< 最终判定的特征类型 / Final classified feature type

  orgtype()
  {
    range = 0;
    edj[Prev] = Nr_nor;
    edj[Next] = Nr_nor;
    ftype = Nor;
    intersect = 2;
  }
};

// ============================================================================
// LiDAR-Specific Point Structures / 各厂商激光雷达点结构体
// ============================================================================

/**
 * @brief Velodyne 点云结构体 / Velodyne Point Structure
 */
namespace velodyne_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D; // x, y, z, padding
  float intensity;
  float time;      ///< 相对时间 / Relative time
  std::uint16_t ring; ///< 线束ID / Ring ID
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(float, time, time)(std::uint16_t, ring, ring))

/**
 * @brief Ouster 点云结构体 / Ouster Point Structure
 */
namespace ouster_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  std::uint32_t t; ///< 时间戳（纳秒）/ Timestamp (nanoseconds)
  std::uint16_t reflectivity;
  uint8_t ring;
  std::uint16_t ambient;
  std::uint32_t range;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace ouster_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
                                  (std::uint32_t, t, t)(std::uint16_t, reflectivity,
                                                        reflectivity)(std::uint8_t, ring, ring)(std::uint16_t, ambient, ambient)(std::uint32_t, range, range))

/**
 * @brief Hesai XT32 点云结构体 / Hesai XT32 Point Structure
 */
namespace xt32_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  double timestamp;
  std::uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace xt32_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(xt32_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(double, timestamp, timestamp)(std::uint16_t, ring, ring))

/**
 * @brief Hesai Pandar128 点云结构体 / Hesai Pandar128 Point Structure
 */
namespace Pandar128_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  uint8_t intensity;
  double timestamp;
  uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace Pandar128_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(Pandar128_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(std::uint8_t, intensity, intensity)(double, timestamp, timestamp)(std::uint16_t, ring, ring))

/**
 * @brief Robosense 点云结构体 / Robosense Point Structure
 */
namespace robosense_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  double timestamp;
  uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace robosense_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(robosense_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(double, timestamp, timestamp)(std::uint16_t, ring, ring))


// ============================================================================
// Preprocess Class / 预处理类
// ============================================================================

/**
 * @brief 点云预处理类 / Point Cloud Preprocessing Class
 *
 * 功能 / Features:
 * - 支持多种激光雷达类型 / Support multiple LiDAR types
 * - LOAM风格特征提取 / LOAM-style feature extraction
 * - 平面/边缘/线特征分类 / Plane/Edge/Wire feature classification
 * - 运动去畸变时间戳计算 / Motion undistortion timestamp calculation
 */
class Preprocess
{
public:
  // ==========================================================================
  // Constructor and Destructor / 构造与析构函数
  // ==========================================================================

  /**
   * @brief 构造函数 / Constructor
   *
   * 初始化所有算法参数为默认值
   * Initializes all algorithm parameters to default values
   */
  Preprocess();

  /**
   * @brief 析构函数 / Destructor
   */
  ~Preprocess();

  // ==========================================================================
  // Public Processing Interface / 公共处理接口
  // ==========================================================================

  /**
   * @brief 处理Livox自定义消息格式点云 / Process Livox custom message format point cloud
   *
   * @param msg Livox自定义消息指针 / Pointer to Livox custom message
   * @param pcl_out 输出点云 / Output point cloud
   */
  void process(const livox_ros_driver::CustomMsg::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out);

  /**
   * @brief 处理标准PointCloud2消息格式点云 / Process standard PointCloud2 message format point cloud
   *
   * @param msg ROS PointCloud2消息指针 / Pointer to ROS PointCloud2 message
   * @param pcl_out 输出点云 / Output point cloud
   */
  void process(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out);

  /**
   * @brief 设置预处理参数 / Set preprocessing parameters
   *
   * @param feat_en 是否启用特征提取 / Enable feature extraction
   * @param lid_type 雷达类型 / LiDAR type
   * @param bld 盲区距离阈值（米）/ Blind zone distance threshold (meters)
   * @param pfilt_num 降采样倍率 / Downsampling factor
   */
  void set(bool feat_en, int lid_type, double bld, int pfilt_num);

  // ==========================================================================
  // Public Point Cloud Containers / 公共点云容器
  // ==========================================================================

  PointCloudXYZI full_point_cloud_;      ///< 完整点云 / Full point cloud
  PointCloudXYZI corner_points_;         ///< 角点/边缘点云 / Corner/edge point cloud
  PointCloudXYZI surface_points_;        ///< 平面点云 / Surface/planar point cloud

  PointCloudXYZI ring_point_buffer_[128]; ///< 按线束缓存的点云，最大支持128线 / Point cloud buffers by ring, max 128 rings
  vector<orgtype> point_features_per_ring_[128]; ///< 每条线的特征信息 / Feature information per ring

  // ==========================================================================
  // Public Configuration Parameters / 公共配置参数
  // ==========================================================================

  int lidar_type;       ///< 雷达类型枚举 / LiDAR type enumeration
  int point_filter_num; ///< 降采样倍率（1=不降采样，2=每2个取1个）/ Downsampling factor (1=no downsampling, 2=take 1 every 2 points)
  int num_scan_lines_;  ///< 扫描线数 / Number of scan lines

  double blind;                    ///< 盲区距离阈值（米）/ Blind zone distance threshold (meters)
  double blind_distance_squared_;  ///< 盲区距离平方（用于快速比较）/ Squared blind zone distance (for fast comparison)
  bool feature_enabled;            ///< 是否启用特征提取 / Feature extraction enabled
  bool given_offset_time;          ///< 输入点云是否已包含精确的时间偏移信息 / Whether input point cloud contains precise time offset information

  ros::Publisher pub_full, pub_surf, pub_corn; ///< ROS发布器（调试用）/ ROS publishers (for debugging)

private:
  // ==========================================================================
  // LiDAR-Specific Handlers / 各类雷达处理函数
  // ==========================================================================

  /**
   * @brief Livox AVIA 处理器 / Livox AVIA handler
   * @param msg Livox自定义消息 / Livox custom message
   */
  void avia_handler(const livox_ros_driver::CustomMsg::ConstPtr &msg);

  /**
   * @brief Ouster 64线处理器 / Ouster 64-beam handler
   * @param msg PointCloud2消息 / PointCloud2 message
   */
  void oust64_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);

  /**
   * @brief Velodyne 处理器 / Velodyne handler
   * @param msg PointCloud2消息 / PointCloud2 message
   */
  void velodyne_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);

  /**
   * @brief Hesai XT32 处理器 / Hesai XT32 handler
   * @param msg PointCloud2消息 / PointCloud2 message
   */
  void xt32_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);

  /**
   * @brief Hesai Pandar128 处理器 / Hesai Pandar128 handler
   * @param msg PointCloud2消息 / PointCloud2 message
   */
  void Pandar128_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);

  /**
   * @brief Robosense 处理器 / Robosense handler
   * @param msg PointCloud2消息 / PointCloud2 message
   */
  void robosense_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);

  /**
   * @brief Intel RealSense L515 处理器 / Intel RealSense L515 handler
   * @param msg PointCloud2消息 / PointCloud2 message
   */
  void l515_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);

  // ==========================================================================
  // Core Feature Extraction Functions / 核心特征提取函数
  // ==========================================================================

  /**
   * @brief 对一条扫描线进行特征提取 / Feature extraction for one scan line
   *
   * LOAM风格的四步特征提取流程：
   * LOAM-style four-step feature extraction pipeline:
   * 1. 平面识别 / Plane identification
   * 2. 边缘跳变检测 / Edge jump detection
   * 3. 小平面提取 / Small plane extraction
   * 4. 降采样与输出 / Downsampling and output
   *
   * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
   * @param ring_features 当前扫描线的特征信息 / Feature information of current scan line
   */
  void give_feature(PointCloudXYZI &current_ring, vector<orgtype> &ring_features);

  /**
   * @brief 发布点云的辅助函数 / Helper function for publishing point cloud
   * @param pl 点云 / Point cloud
   * @param ct 时间戳 / Timestamp
   */
  void pub_func(PointCloudXYZI &pl, const ros::Time &ct);

  /**
   * @brief 判断一组点是否构成平面 / Determine if a group of points forms a plane
   *
   * 使用自适应阈值和点间距均匀性检查
   * Uses adaptive thresholds and inter-point distance uniformity check
   *
   * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
   * @param ring_features 特征信息 / Feature information
   * @param i_cur 起始点索引 / Starting point index
   * @param i_nex 输出的终止点索引 / Output ending point index
   * @param curr_direct 输出的平面法向量 / Output plane normal vector
   * @return 1=平面, 0=非平面, 2=包含无效点 / 1=plane, 0=non-plane, 2=contains invalid points
   */
  int plane_judge(const PointCloudXYZI &current_ring, vector<orgtype> &ring_features, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct);

  /**
   * @brief 判断是否为小平面 / Determine if it's a small plane
   * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
   * @param ring_features 特征信息 / Feature information
   * @param i_cur 当前点索引 / Current point index
   * @param i_nex 下一点索引 / Next point index
   * @param curr_direct 平面法向量 / Plane normal vector
   * @return true=是小平面 / true=is small plane
   */
  bool small_plane(const PointCloudXYZI &current_ring, vector<orgtype> &ring_features, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct);

  /**
   * @brief 判断是否为深度跳变的边缘 / Determine if it's an edge with depth jump
   *
   * 检查邻域点的距离变化，判断是否为真实的物体边缘
   * Checks distance changes in neighborhood to determine if it's a real object edge
   *
   * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
   * @param ring_features 特征信息 / Feature information
   * @param i 当前点索引 / Current point index
   * @param nor_dir 检查方向（Prev或Next）/ Check direction (Prev or Next)
   * @return true=是边缘跳变 / true=is edge jump
   */
  bool edge_jump_judge(const PointCloudXYZI &current_ring, vector<orgtype> &ring_features, uint i, Surround nor_dir);

  // ==========================================================================
  // Algorithm Parameters / 算法参数
  // ==========================================================================

  // --- 平面检测参数 / Plane Detection Parameters ---
  int group_size;  ///< 判断平面的最小点数 / Minimum number of points for plane detection

  double distance_scale_factor_;  ///< 距离自适应阈值的缩放因子 / Scale factor for distance-adaptive threshold
  double distance_offset_;        ///< 距离自适应阈值的偏移量 / Offset for distance-adaptive threshold
  double far_point_threshold_;    ///< 远点距离阈值 / Far point distance threshold

  double limit_maxmid;  ///< 最大距离/中间距离的比值阈值 / Max/mid distance ratio threshold
  double limit_midmin;  ///< 中间距离/最小距离的比值阈值 / Mid/min distance ratio threshold
  double limit_maxmin;  ///< 最大距离/最小距离的比值阈值（非AVIA）/ Max/min distance ratio threshold (non-AVIA)

  double point_to_line_ratio_threshold_;  ///< 点到直线距离比率阈值 / Point-to-line distance ratio threshold

  // --- 边缘检测参数 / Edge Detection Parameters ---
  double jump_up_limit;    ///< 向上跳变角度阈值（余弦值）/ Upward jump angle threshold (cosine)
  double jump_down_limit;  ///< 向下跳变角度阈值（余弦值）/ Downward jump angle threshold (cosine)
  double cos_160_degrees_; ///< 160度的余弦值 / Cosine of 160 degrees

  double edge_distance_ratio_;  ///< 边缘距离比率阈值 / Edge distance ratio threshold
  double edge_distance_diff_;   ///< 边缘距离差值阈值 / Edge distance difference threshold

  // --- 小平面检测参数 / Small Plane Detection Parameters ---
  double smallp_intersect;  ///< 小平面交叉角度阈值（余弦值）/ Small plane intersection angle threshold (cosine)
  double smallp_ratio;      ///< 小平面距离比率阈值 / Small plane distance ratio threshold

  // --- 临时计算变量 / Temporary Calculation Variables ---
  double vector_x_, vector_y_, vector_z_;  ///< 向量分量（避免重复分配）/ Vector components (avoid repeated allocation)
};

typedef std::shared_ptr<Preprocess> PreprocessPtr;

#endif // PREPROCESS_NEW_H_