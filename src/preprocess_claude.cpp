/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

/**
 * @file preprocess_new.cpp
 * @brief 点云预处理模块（重构版） / Point Cloud Preprocessing Module (Refactored)
 *
 * 功能 / Features:
 * - 支持多种激光雷达类型 / Support multiple LiDAR types
 * - LOAM风格特征提取 / LOAM-style feature extraction
 * - 平面/边缘/线特征分类 / Plane/Edge/Wire feature classification
 * - 运动去畸变时间戳计算 / Motion undistortion timestamp calculation
 *
 * 支持的雷达 / Supported LiDARs:
 * - Livox AVIA (type 1)
 * - Intel RealSense L515 (type 2)
 * - Velodyne VLP-16 (type 4)
 * - Ouster OS1-64 (type 5)
 * - Hesai Pandar 128 (type 6)
 * - Hesai XT32 (type 7)
 * - Robosense (type 8)
 *
 * 重构改进 / Refactoring Improvements:
 * - 修复 disB 初始化bug / Fixed disB initialization bug
 * - 使用描述性变量名 / Descriptive variable names
 * - 添加详细注释和文档 / Added comprehensive comments
 * - 定义magic numbers为常量 / Defined magic numbers as constants
 */

#include "preprocess_new.h"

// ============================================================================
// Return Codes for Internal Functions / 内部函数返回码
// ============================================================================
#define RETURN0 0x00
#define RETURN0AND1 0x10

// ============================================================================
// Physical and Mathematical Constants / 物理和数学常量
// ============================================================================

// 时间和角度转换常量 / Time and Angle Conversion Constants
const double TIME_UNIT_MS = 0.004166667;  // 240Hz扫描频率对应时间间隔 / Time interval for 240Hz scan rate
const double DEG_TO_RAD_COEFF = 57.29578;  // 弧度转角度系数 (180/π) / Radian to degree coefficient
const double RAD_TO_DEG_COEFF = 57.2957;   // 弧度转角度系数的另一个精度版本 / Alternative precision radian to degree coefficient

// 特定角度的余弦值常量 / Cosine Values for Specific Angles
const double COS_172_5_DEG = 0.991234;  // cos(172.5°)，用于小平面判断 / Used in small plane detection

// 距离和角速度常量 / Distance and Angular Velocity Constants
const double DEFAULT_OMEGA_L = 3.61;  // 默认扫描角速度 (deg/ms)，对应10Hz转速 / Default scan angular velocity (deg/ms), corresponds to 10Hz rotation
const double FULL_ROTATION_DEG = 360.0;  // 完整旋转角度 / Full rotation angle in degrees

// 线束数量限制 / Scan Line Limits
const int MAX_LINE_NUM = 64;  // Velodyne和XT32处理中使用的最大线束数 / Maximum scan lines used in Velodyne and XT32 processing

// ============================================================================
// orgtype Structure Semantic Documentation / orgtype 结构体语义说明
// ============================================================================
/**
 * orgtype 结构体各字段语义说明 / Semantic Description of orgtype Fields:
 *
 * - range: 在 AVIA 中存储 xy平面距离的平方 (squared distance in xy-plane)
 *          在其他雷达中可能存储不同的距离值
 *          See: line 171, 319, 468 etc.
 *
 * - dista: 存储与相邻点距离的平方 (squared distance to neighbor point)
 *          用于判断点云的连续性和密度
 *          See: line 175, 323, 472 etc.
 *
 * - angle[2]: 存储与前后点夹角的余弦值 (cosine of angles with Prev/Next points)
 *             angle[0] = angle with previous point
 *             angle[1] = angle with next point
 *             See: line 838
 *
 * - intersect: 前后两个向量的交叉角度余弦值 (cosine of intersection angle)
 *              用于判断点是否在平面上
 *              See: line 846
 *
 * - edj[2]: 前后方向的边缘跳变类型 (edge jump types for Prev/Next directions)
 *           edj[0] = edge type toward previous point
 *           edj[1] = edge type toward next point
 *
 * - ftype: 最终判定的特征类型 (final classified feature type)
 *          取值范围：Nor, Poss_Plane, Real_Plane, Edge_Jump, Edge_Plane, Wire, ZeroPoint
 */

// ============================================================================
// Constructor: Initialize Parameters / 构造函数：初始化参数
// ============================================================================
/**
 * @brief 构造函数，初始化所有算法参数 / Constructor, initialize all algorithm parameters
 *
 * 初始化内容 / Initialization includes:
 * - 特征提取开关 / Feature extraction switch
 * - 雷达类型和线束数 / LiDAR type and scan line count
 * - 平面/边缘检测阈值 / Plane/edge detection thresholds
 * - 角度阈值（转换为余弦值） / Angle thresholds (converted to cosine values)
 */
Preprocess::Preprocess() : feature_enabled(0), lidar_type(AVIA), blind(0.01), point_filter_num(1)
{
  // 远点阈值 / Far point threshold
  // 用于判断点是否超出有效范围 / Used to determine if point exceeds valid range
  inf_bound = 10;

  // 默认 Livox AVIA 是6线（非重复扫描模式下等效）
  // Default Livox AVIA has 6 scan lines (equivalent in non-repetitive scan mode)
  num_scan_lines_ = 6;

  // 参与平面判断的连续点数量 / Number of consecutive points for plane detection
  group_size = 8;

  // 距离自适应阈值参数 / Distance-adaptive threshold parameters
  // 公式：threshold = distance_scale_factor_ * range + distance_offset_
  // Formula: threshold = distance_scale_factor_ * range + distance_offset_
  // 原理：远距离点误差更大，需要更宽松的阈值 / Rationale: farther points have larger errors, need looser thresholds
  distance_scale_factor_ = 0.01;  // disA: 距离缩放因子 / Distance scale factor
  distance_offset_ = 0.1;          // disB: 距离偏移量 / Distance offset (BUGFIX: was incorrectly assigned to disA twice in original)

  // 点到直线距离比率阈值 / Point-to-line distance ratio threshold
  // 用于平面判断：(两点距离平方) / (最大偏离距离) 必须 > 此阈值
  // Used for plane detection: (squared distance between endpoints) / (max deviation) must exceed this threshold
  point_to_line_ratio_threshold_ = 225;

  // 平面平滑度阈值 / Plane smoothness thresholds
  // 用于判断点间距离的均匀性，距离比值不应超过这些阈值
  // Used to judge uniformity of inter-point distances, distance ratios should not exceed these thresholds
  limit_maxmid = 6.25;  // 最大距离 / 中间距离的最大比值 / Max ratio: max_distance / mid_distance
  limit_midmin = 6.25;  // 中间距离 / 最小距离的最大比值 / Max ratio: mid_distance / min_distance
  limit_maxmin = 3.24;  // 最大距离 / 最小距离的最大比值（非AVIA雷达）/ Max ratio: max_distance / min_distance (non-AVIA LiDARs)

  // 角度阈值（度数，后续会转换为余弦值）/ Angle thresholds (in degrees, will be converted to cosine values)
  jump_up_limit = 170.0;      // 向上跳变角度阈值，接近180度表示背面 / Upward jump angle threshold, near 180° indicates backside
  jump_down_limit = 8.0;      // 向下跳变角度阈值，接近0度表示遮挡边缘 / Downward jump angle threshold, near 0° indicates occlusion edge
  cos_160_degrees_ = 160.0;   // 160度阈值，用于边缘跳变判断 / 160° threshold for edge jump detection

  // 边缘判断参数 / Edge detection parameters
  edge_distance_ratio_ = 2;    // edgea: 边缘距离比率 / Edge distance ratio
  edge_distance_diff_ = 0.1;   // edgeb: 边缘距离差值 / Edge distance difference

  // 小平面判断参数 / Small plane detection parameters
  smallp_intersect = 172.5;    // 小平面交叉角度阈值 / Small plane intersection angle threshold
  smallp_ratio = 1.2;          // 小平面距离比率阈值 / Small plane distance ratio threshold

  // 时间偏移标志 / Time offset flag
  given_offset_time = false;   // 是否给定了精确的时间偏移 / Whether precise time offset is provided

  // 将角度转换为余弦值，便于后续计算点积对比 / Convert angles to cosine values for efficient dot product comparisons
  // 原理：cos(angle) = dot(v1, v2) / (|v1| * |v2|)，避免反复计算 acos
  // Rationale: cos(angle) = dot(v1, v2) / (|v1| * |v2|), avoid repeated acos calculations
  jump_up_limit = cos(jump_up_limit / 180 * M_PI);
  jump_down_limit = cos(jump_down_limit / 180 * M_PI);
  cos_160_degrees_ = cos(cos_160_degrees_ / 180 * M_PI);
  smallp_intersect = cos(smallp_intersect / 180 * M_PI);
}

Preprocess::~Preprocess() {}

// ============================================================================
// Public Interface: Parameter Configuration / 公共接口：参数配置
// ============================================================================

/**
 * @brief 设置预处理参数 / Set preprocessing parameters
 *
 * @param feat_en 是否启用特征提取 / Whether to enable feature extraction
 * @param lid_type 雷达类型 (AVIA=1, L515=2, VELO16=4, OUST64=5, etc.)
 * @param bld 盲区阈值（米）/ Blind zone threshold (meters)
 * @param pfilt_num 降采样倍率（1=不降采样）/ Downsampling factor (1=no downsampling)
 *
 * @note 盲区用于过滤过近的点，避免噪声 / Blind zone filters out points too close, avoiding noise
 */
void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num)
{
  feature_enabled = feat_en;
  lidar_type = lid_type;
  blind = bld;
  blind_distance_squared_ = blind * blind;  // 存储平方值，避免重复计算 / Store squared value to avoid repeated computation
  point_filter_num = pfilt_num;
}

// ============================================================================
// Main Processing Entry Points / 主处理入口
// ============================================================================

/**
 * @brief 处理 Livox CustomMsg 格式点云 / Process Livox CustomMsg format point cloud
 *
 * @param msg Livox 自定义消息指针 / Pointer to Livox custom message
 * @param pcl_out 输出点云（平面点）/ Output point cloud (surface points)
 *
 * @note Livox AVIA 特点 / AVIA characteristics:
 *       - 6条非重复扫描线 / 6 non-repetitive scan lines
 *       - 约240Hz扫描频率 / ~240Hz scan rate
 *       - 需要tag过滤无效点 / Requires tag filtering for invalid points
 */
void Preprocess::process(const livox_ros_driver::CustomMsg::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
  avia_handler(msg);
  *pcl_out = surface_points_;  // 输出提取后的平面点 / Output extracted surface points
}

/**
 * @brief 处理标准 PointCloud2 格式点云 / Process standard PointCloud2 format point cloud
 *
 * @param msg ROS PointCloud2 消息指针 / Pointer to ROS PointCloud2 message
 * @param pcl_out 输出点云（平面点）/ Output point cloud (surface points)
 *
 * @note 根据 lidar_type 自动调用对应的处理函数 / Automatically calls corresponding handler based on lidar_type
 */
void Preprocess::process(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
  switch (lidar_type)
  {
  case OUST64:
    oust64_handler(msg);
    break;

  case VELO16:
    velodyne_handler(msg);
    break;

  case L515:
    l515_handler(msg);
    break;

  case XT32:
    xt32_handler(msg);
    break;

  case PANDAR128:
    Pandar128_handler(msg);
    break;

  case ROBOSENSE:
    robosense_handler(msg);
    break;

  default:
    printf("Error LiDAR Type: %d \n", lidar_type);
    break;
  }
  *pcl_out = surface_points_;
}

// ============================================================================
// LiDAR-Specific Handlers / 各类激光雷达处理函数
// ============================================================================

/**
 * @brief 处理 Livox AVIA 激光雷达数据 / Process Livox AVIA LiDAR data
 *
 * 功能 / Functionality:
 * - 解析 Livox 自定义消息格式 / Parse Livox custom message format
 * - 提取6条扫描线的点云 / Extract point cloud from 6 scan lines
 * - 计算相对时间戳（纳秒 → 秒）/ Calculate relative timestamps (nanoseconds → seconds)
 * - 可选特征提取（平面/边缘检测）/ Optional feature extraction (plane/edge detection)
 *
 * @param msg Livox 自定义消息指针 / Pointer to Livox custom message
 *
 * @note AVIA 雷达特点 / AVIA characteristics:
 *       - 使用 tag 字段过滤：0x10表示正常回波 / Use tag field for filtering: 0x10 indicates normal echo
 *       - offset_time 单位是纳秒 / offset_time unit is nanoseconds
 *       - curvature 字段存储相对时间（秒）/ curvature field stores relative time (seconds)
 */
void Preprocess::avia_handler(const livox_ros_driver::CustomMsg::ConstPtr &msg)
{
  // 清空输出容器 / Clear output containers
  surface_points_.clear();
  corner_points_.clear();
  full_point_cloud_.clear();

  double t1 = omp_get_wtime();
  int plsize = msg->point_num;

  corner_points_.reserve(plsize);
  surface_points_.reserve(plsize);
  full_point_cloud_.resize(plsize);

  // 清空各线束的缓存 / Clear ring buffers
  for (int i = 0; i < num_scan_lines_; i++)
  {
    ring_point_buffer_[i].clear();
    ring_point_buffer_[i].reserve(plsize);
  }
  uint valid_num = 0;

  // ============================================================================
  // Feature-Enabled Mode / 特征提取模式
  // ============================================================================
  if (feature_enabled)
  {
    // --- Step 1: Parse Livox Points and Organize by Ring / 解析Livox点云并按线束组织 ---
    for (uint i = 1; i < plsize; i++)
    {
      // 质量过滤 / Quality filtering:
      // - 0x30 是状态掩码 / 0x30 is status mask
      // - 0x10 表示正常回波 / 0x10 indicates normal echo
      // - 过滤掉回波质量差的点和线数异常的点 / Filter out poor quality echoes and invalid line numbers
      if ((msg->points[i].line < num_scan_lines_) && ((msg->points[i].tag & 0x30) == 0x10))
      {
        full_point_cloud_[i].x = msg->points[i].x;
        full_point_cloud_[i].y = msg->points[i].y;
        full_point_cloud_[i].z = msg->points[i].z;
        full_point_cloud_[i].intensity = msg->points[i].reflectivity;

        // 关键：将 offset_time (纳秒) 转换为秒，并存储在 curvature 字段中
        // Critical: Convert offset_time (nanoseconds) to seconds and store in curvature field
        // 注意：这里的 curvature 不是曲率，而是相对时间！用于运动补偿
        // Note: curvature here is NOT curvature, but relative time! Used for motion compensation
        full_point_cloud_[i].curvature = msg->points[i].offset_time / float(1000000);

        // 去除静止点或重复点（距离变化极小）/ Remove static or duplicate points (minimal distance change)
        // 原理：连续两点距离变化 < 1e-7 认为是重复点或静止点
        // Rationale: If distance change between consecutive points < 1e-7, consider as duplicate or static
        bool is_new = false;
        if ((abs(full_point_cloud_[i].x - full_point_cloud_[i - 1].x) > 1e-7) ||
            (abs(full_point_cloud_[i].y - full_point_cloud_[i - 1].y) > 1e-7) ||
            (abs(full_point_cloud_[i].z - full_point_cloud_[i - 1].z) > 1e-7))
        {
          ring_point_buffer_[msg->points[i].line].push_back(full_point_cloud_[i]);
        }
      }
    }

    static int count = 0;
    static double time = 0.0;
    count++;
    double t0 = omp_get_wtime();

    // --- Step 2: Feature Extraction for Each Scan Line / 逐线特征提取 ---
    for (int j = 0; j < num_scan_lines_; j++)
    {
      if (ring_point_buffer_[j].size() <= 5) continue;

      pcl::PointCloud<PointType> &current_ring = ring_point_buffer_[j];
      plsize = current_ring.size();
      vector<orgtype> &ring_features = point_features_per_ring_[j];
      ring_features.clear();
      ring_features.resize(plsize);
      plsize--;

      // 预计算点的距离和相邻点间距 / Pre-calculate point distances and neighbor spacings
      // 原理：提前计算好距离，避免在特征提取中重复计算
      // Rationale: Pre-calculate distances to avoid repeated computation during feature extraction
      for (uint i = 0; i < plsize; i++)
      {
        // 水平距离平方（xy平面）/ Squared horizontal distance (xy-plane)
        ring_features[i].range = current_ring[i].x * current_ring[i].x + current_ring[i].y * current_ring[i].y;

        // 相邻点欧氏距离平方 / Squared Euclidean distance to neighbor
        vector_x_ = current_ring[i].x - current_ring[i + 1].x;
        vector_y_ = current_ring[i].y - current_ring[i + 1].y;
        vector_z_ = current_ring[i].z - current_ring[i + 1].z;
        ring_features[i].dista = vector_x_ * vector_x_ + vector_y_ * vector_y_ + vector_z_ * vector_z_;
      }
      ring_features[plsize].range = current_ring[plsize].x * current_ring[plsize].x + current_ring[plsize].y * current_ring[plsize].y;

      // 核心：提取特征点 / Core: Extract feature points
      give_feature(current_ring, ring_features);
    }
    time += omp_get_wtime() - t0;
    printf("Feature extraction time: %lf \n", time / count);
  }
  // ============================================================================
  // Non-Feature Mode: Simple Downsampling / 非特征模式：简单降采样
  // ============================================================================
  else
  {
    for (uint i = 0; i < plsize; i++)
    {
      // 线束数量检查 / Line number check
      if ((msg->points[i].line < num_scan_lines_))
      {
        valid_num++;

        full_point_cloud_[i].x = msg->points[i].x;
        full_point_cloud_[i].y = msg->points[i].y;
        full_point_cloud_[i].z = msg->points[i].z;
        full_point_cloud_[i].intensity = msg->points[i].reflectivity;
        full_point_cloud_[i].curvature = msg->points[i].offset_time / float(1000000);

        // 处理时间跳变或初始化 / Handle time jumps or initialization
        // 原理：检测时间差是否合理（< 1.0秒），否则使用补救值
        // Rationale: Check if time difference is reasonable (< 1.0s), otherwise use fallback value
        if (i == 0)
          full_point_cloud_[i].curvature = fabs(full_point_cloud_[i].curvature) < 1.0 ? full_point_cloud_[i].curvature : 0.0;
        else
        {
          full_point_cloud_[i].curvature = fabs(full_point_cloud_[i].curvature - full_point_cloud_[i - 1].curvature) < 1.0
                                     ? full_point_cloud_[i].curvature
                                     : full_point_cloud_[i - 1].curvature + TIME_UNIT_MS; // 240Hz采样率的补救 / Fallback for 240Hz sampling rate
        }

        // 降采样与盲区过滤 / Downsampling and blind zone filtering
        if (valid_num % point_filter_num == 0)
        {
          if (full_point_cloud_[i].x * full_point_cloud_[i].x + full_point_cloud_[i].y * full_point_cloud_[i].y + full_point_cloud_[i].z * full_point_cloud_[i].z >= blind_distance_squared_)
          {
            surface_points_.push_back(full_point_cloud_[i]);
          }
        }
      }
    }
  }
  printf("[ Preprocess ] Output point number: %zu \n", surface_points_.points.size());
}

/**
 * @brief Intel Realsense L515 激光雷达处理器 / Intel Realsense L515 LiDAR handler
 *
 * @param msg ROS PointCloud2 消息 / ROS PointCloud2 message
 *
 * @note L515 特点 / L515 characteristics:
 *       - RGB-D 相机，包含彩色信息 / RGB-D camera with color information
 *       - 通常是快照式，没有行内时间偏移 / Typically snapshot-style, no within-frame time offset
 *       - RGB 信息存储在 normal_x/y/z 字段 / RGB info stored in normal_x/y/z fields
 */
void Preprocess::l515_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  surface_points_.clear();
  corner_points_.clear();
  full_point_cloud_.clear();

  pcl::PointCloud<pcl::PointXYZRGB> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.size();
  corner_points_.reserve(plsize);
  surface_points_.reserve(plsize);

  double time_stamp = msg->header.stamp.toSec();

  for (int i = 0; i < pl_orig.points.size(); i++)
  {
    // 降采样 / Downsampling
    if (i % point_filter_num != 0) continue;

    double range = pl_orig.points[i].x * pl_orig.points[i].x +
                   pl_orig.points[i].y * pl_orig.points[i].y +
                   pl_orig.points[i].z * pl_orig.points[i].z;

    // 盲区过滤 / Blind zone filtering
    if (range < blind_distance_squared_) continue;

    // 转换 RGB 信息到法向量字段（特定用法）/ Convert RGB info to normal fields (specific usage)
    PointType added_pt;
    added_pt.x = pl_orig.points[i].x;
    added_pt.y = pl_orig.points[i].y;
    added_pt.z = pl_orig.points[i].z;
    added_pt.normal_x = pl_orig.points[i].r;
    added_pt.normal_y = pl_orig.points[i].g;
    added_pt.normal_z = pl_orig.points[i].b;

    added_pt.curvature = 0.0;  // L515通常是快照式，没有行内时间偏移 / L515 is typically snapshot-style, no within-frame time offset
    surface_points_.points.push_back(added_pt);
  }
  cout << "pl size:: " << pl_orig.points.size() << endl;
}

/**
 * @brief Ouster 64线雷达处理器 / Ouster 64-beam LiDAR handler
 *
 * @param msg ROS PointCloud2 消息 / ROS PointCloud2 message
 *
 * @note Ouster 特点 / Ouster characteristics:
 *       - 点云自带 't' 时间戳字段（纳秒）/ Points have 't' timestamp field (nanoseconds)
 *       - 支持特征提取和非特征两种模式 / Supports both feature extraction and non-feature modes
 *       - 非特征模式下按时间排序输出 / Outputs sorted by time in non-feature mode
 */
void Preprocess::oust64_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  surface_points_.clear();
  corner_points_.clear();
  full_point_cloud_.clear();

  pcl::PointCloud<ouster_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.size();
  corner_points_.reserve(plsize);
  surface_points_.reserve(plsize);

  if (feature_enabled)
  {
    // --- Feature Extraction Mode / 特征提取模式 ---

    // 清理缓存 / Clear buffers
    for (int i = 0; i < num_scan_lines_; i++)
    {
      ring_point_buffer_[i].clear();
      ring_point_buffer_[i].reserve(plsize);
    }

    // 遍历并分线存储 / Traverse and organize by ring
    for (uint i = 0; i < plsize; i++)
    {
      double range = pl_orig.points[i].x * pl_orig.points[i].x +
                     pl_orig.points[i].y * pl_orig.points[i].y +
                     pl_orig.points[i].z * pl_orig.points[i].z;
      if (range < blind_distance_squared_) continue;

      PointType added_pt;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;

      // 计算偏航角（未在下面直接使用，但通常用于辅助判断）
      // Calculate yaw angle (not directly used below, but typically for auxiliary judgment)
      double yaw_angle = atan2(added_pt.y, added_pt.x) * DEG_TO_RAD_COEFF;
      if (yaw_angle >= 180.0) yaw_angle -= FULL_ROTATION_DEG;
      if (yaw_angle <= -180.0) yaw_angle += FULL_ROTATION_DEG;

      // Ouster点包含 't' 字段 (纳秒)，转为毫秒存入 curvature
      // Ouster points have 't' field (nanoseconds), convert to milliseconds and store in curvature
      added_pt.curvature = pl_orig.points[i].t / 1e6;

      if (pl_orig.points[i].ring < num_scan_lines_)
      {
        ring_point_buffer_[pl_orig.points[i].ring].push_back(added_pt);
      }
    }

    // 逐线特征提取 / Feature extraction per ring
    for (int j = 0; j < num_scan_lines_; j++)
    {
      PointCloudXYZI &current_ring = ring_point_buffer_[j];
      int linesize = current_ring.size();
      vector<orgtype> &ring_features = point_features_per_ring_[j];
      ring_features.clear();
      ring_features.resize(linesize);
      linesize--;

      for (uint i = 0; i < linesize; i++)
      {
        ring_features[i].range = sqrt(current_ring[i].x * current_ring[i].x + current_ring[i].y * current_ring[i].y);
        vector_x_ = current_ring[i].x - current_ring[i + 1].x;
        vector_y_ = current_ring[i].y - current_ring[i + 1].y;
        vector_z_ = current_ring[i].z - current_ring[i + 1].z;
        ring_features[i].dista = vector_x_ * vector_x_ + vector_y_ * vector_y_ + vector_z_ * vector_z_;
      }
      ring_features[linesize].range = sqrt(current_ring[linesize].x * current_ring[linesize].x + current_ring[linesize].y * current_ring[linesize].y);
      give_feature(current_ring, ring_features);
    }
  }
  else
  {
    // --- Non-Feature Mode / 非特征提取模式 ---
    double time_stamp = msg->header.stamp.toSec();
    for (int i = 0; i < pl_orig.points.size(); i++)
    {
      if (i % point_filter_num != 0) continue;

      double range = pl_orig.points[i].x * pl_orig.points[i].x +
                     pl_orig.points[i].y * pl_orig.points[i].y +
                     pl_orig.points[i].z * pl_orig.points[i].z;

      if (range < blind_distance_squared_) continue;

      PointType added_pt;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;

      added_pt.curvature = pl_orig.points[i].t / 1e6; // ms

      surface_points_.points.push_back(added_pt);
    }

    // 按时间排序点云，有助于某些算法的处理顺序
    // Sort point cloud by time, helpful for processing order in some algorithms
    std::sort(surface_points_.points.begin(), surface_points_.points.end(), [](const PointType &a, const PointType &b) {
      return a.curvature < b.curvature;
    });
  }
}

/**
 * @brief Velodyne 16线处理器 / Velodyne 16-beam handler
 *
 * @param msg ROS PointCloud2 消息 / ROS PointCloud2 message
 *
 * @note Velodyne 难点 / Velodyne challenges:
 *       - 处理可能缺失的逐点时间戳，通过旋转角度估算相对时间
 *         Handle potentially missing per-point timestamps, estimate relative time from rotation angle
 *       - 角速度估算：omega_l = 360° / scan_period
 *         Angular velocity estimation: omega_l = 360° / scan_period
 *       - 10Hz转速 → omega_l ≈ 3.61 deg/ms
 *         10Hz rotation → omega_l ≈ 3.61 deg/ms
 */
void Preprocess::velodyne_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  surface_points_.clear();
  corner_points_.clear();
  full_point_cloud_.clear();

  pcl::PointCloud<velodyne_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  if (plsize == 0) return;
  surface_points_.reserve(plsize);

  // 辅助变量：用于通过角度计算时间 / Auxiliary variables for time calculation from angle
  bool is_first[MAX_LINE_NUM];
  double yaw_fp[MAX_LINE_NUM] = {0};      // 每一线的起始yaw角 / Starting yaw angle for each ring
  double omega_l = DEFAULT_OMEGA_L;       // 扫描角速度 (deg/ms, 对应10Hz转速) / Scan angular velocity (deg/ms, for 10Hz rotation)
  float yaw_last[MAX_LINE_NUM] = {0.0};   // 上一个点的yaw角 / Previous point's yaw angle
  float time_last[MAX_LINE_NUM] = {0.0};  // 上一个点的时间 / Previous point's time

  // 检查原始数据中是否包含有效的时间信息 / Check if original data contains valid time information
  if (pl_orig.points[plsize - 1].time > 0)
  {
    given_offset_time = true;
  }
  else
  {
    given_offset_time = false;
    memset(is_first, true, sizeof(is_first));

    // 寻找同一线的最后一个点来估算总的角度范围
    // Find the last point of the same ring to estimate total angle range
    double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * DEG_TO_RAD_COEFF;
    double yaw_end = yaw_first;
    int layer_first = pl_orig.points[0].ring;

    for (uint i = plsize - 1; i > 0; i--)
    {
      if (pl_orig.points[i].ring == layer_first)
      {
        yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * DEG_TO_RAD_COEFF;
        break;
      }
    }
  }

  if (feature_enabled)
  {
    // --- Feature Extraction Mode / 特征提取模式 ---
    for (int i = 0; i < num_scan_lines_; i++)
    {
      ring_point_buffer_[i].clear();
      ring_point_buffer_[i].reserve(plsize);
    }

    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      int layer = pl_orig.points[i].ring;
      if (layer >= num_scan_lines_) continue;

      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = pl_orig.points[i].time / 1000.0;  // 转换为毫秒 / Convert to milliseconds

      // 如果没有给定时间，则根据角度进行线性插值计算时间
      // If time not provided, calculate from angle using linear interpolation
      if (!given_offset_time)
      {
        double yaw_angle = atan2(added_pt.y, added_pt.x) * RAD_TO_DEG_COEFF;

        if (is_first[layer])
        {
          yaw_fp[layer] = yaw_angle;
          is_first[layer] = false;
          added_pt.curvature = 0.0;
          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
          continue;
        }

        // 计算相对于起始点的角度差 / Calculate angle difference relative to starting point
        // 原理：time = angle_diff / angular_velocity
        // Rationale: time = angle_diff / angular_velocity
        if (yaw_angle <= yaw_fp[layer])
        {
          added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
        }
        else
        {
          added_pt.curvature = (yaw_fp[layer] - yaw_angle + FULL_ROTATION_DEG) / omega_l;
        }

        // 防止时间回绕 / Prevent time wraparound
        if (added_pt.curvature < time_last[layer])
          added_pt.curvature += FULL_ROTATION_DEG / omega_l;

        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
      }

      ring_point_buffer_[layer].points.push_back(added_pt);
    }

    // 逐线特征提取 / Feature extraction per ring
    for (int j = 0; j < num_scan_lines_; j++)
    {
      PointCloudXYZI &current_ring = ring_point_buffer_[j];
      int linesize = current_ring.size();
      if (linesize < 2) continue;

      vector<orgtype> &ring_features = point_features_per_ring_[j];
      ring_features.clear();
      ring_features.resize(linesize);
      linesize--;

      for (uint i = 0; i < linesize; i++)
      {
        ring_features[i].range = sqrt(current_ring[i].x * current_ring[i].x + current_ring[i].y * current_ring[i].y);
        vector_x_ = current_ring[i].x - current_ring[i + 1].x;
        vector_y_ = current_ring[i].y - current_ring[i + 1].y;
        vector_z_ = current_ring[i].z - current_ring[i + 1].z;
        ring_features[i].dista = vector_x_ * vector_x_ + vector_y_ * vector_y_ + vector_z_ * vector_z_;
      }
      ring_features[linesize].range = sqrt(current_ring[linesize].x * current_ring[linesize].x + current_ring[linesize].y * current_ring[linesize].y);
      give_feature(current_ring, ring_features);
    }
  }
  else
  {
    // --- Non-Feature Mode / 非特征提取模式 ---
    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = pl_orig.points[i].time / 1000.0;

      if (!given_offset_time)
      {
        int layer = pl_orig.points[i].ring;
        double yaw_angle = atan2(added_pt.y, added_pt.x) * RAD_TO_DEG_COEFF;

        if (is_first[layer])
        {
          yaw_fp[layer] = yaw_angle;
          is_first[layer] = false;
          added_pt.curvature = 0.0;
          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
          continue;
        }

        if (yaw_angle <= yaw_fp[layer])
        {
          added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
        }
        else
        {
          added_pt.curvature = (yaw_fp[layer] - yaw_angle + FULL_ROTATION_DEG) / omega_l;
        }

        if (added_pt.curvature < time_last[layer])
          added_pt.curvature += FULL_ROTATION_DEG / omega_l;

        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
      }

      if (i % point_filter_num == 0)
      {
        if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_distance_squared_)
        {
          surface_points_.points.push_back(added_pt);
        }
      }
    }
  }
}

/**
 * @brief Hesai Pandar128 处理器 / Hesai Pandar128 handler
 *
 * @param msg ROS PointCloud2 消息 / ROS PointCloud2 message
 *
 * @note Pandar128 特点 / Pandar128 characteristics:
 *       - 128线高密度点云 / 128-beam high-density point cloud
 *       - 自带 timestamp 字段 / Has built-in timestamp field
 *       - intensity 需要归一化 (0-255 → 0.0-1.0) / Intensity needs normalization (0-255 → 0.0-1.0)
 */
void Preprocess::Pandar128_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  surface_points_.clear();

  pcl::PointCloud<Pandar128_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  surface_points_.reserve(plsize);

  double time_head = pl_orig.points[0].timestamp;

  for (int i = 0; i < plsize; i++)
  {
    PointType added_pt;

    added_pt.normal_x = 0;
    added_pt.normal_y = 0;
    added_pt.normal_z = 0;
    added_pt.x = pl_orig.points[i].x;
    added_pt.y = pl_orig.points[i].y;
    added_pt.z = pl_orig.points[i].z;
    added_pt.intensity = static_cast<float>(pl_orig.points[i].intensity) / 255.0f;  // 归一化强度 / Normalize intensity

    // 计算相对时间 (ms) / Calculate relative time (ms)
    added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;

    if (i % point_filter_num == 0)
    {
      if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_distance_squared_)
      {
        surface_points_.points.push_back(added_pt);
      }
    }
  }

  // 按时间排序 / Sort by time
  auto comparePoints = [](const PointType& a, const PointType& b) -> bool
  {
    return a.curvature < b.curvature;
  };
  std::sort(surface_points_.points.begin(), surface_points_.points.end(), comparePoints);
}

/**
 * @brief Hesai XT32 处理器（类似Velodyne处理逻辑）/ Hesai XT32 handler (similar to Velodyne logic)
 *
 * @param msg ROS PointCloud2 消息 / ROS PointCloud2 message
 *
 * @note XT32 特点 / XT32 characteristics:
 *       - 32线机械旋转雷达 / 32-beam mechanical rotating LiDAR
 *       - 可能需要根据角度估算时间 / May need time estimation from angle
 *       - 支持特征提取和非特征两种模式 / Supports both feature and non-feature modes
 */
void Preprocess::xt32_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  surface_points_.clear();
  corner_points_.clear();
  full_point_cloud_.clear();

  pcl::PointCloud<xt32_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  surface_points_.reserve(plsize);

  bool is_first[MAX_LINE_NUM];
  double yaw_fp[MAX_LINE_NUM] = {0};
  double omega_l = DEFAULT_OMEGA_L;
  float yaw_last[MAX_LINE_NUM] = {0.0};
  float time_last[MAX_LINE_NUM] = {0.0};

  // 检查是否自带时间戳 / Check if timestamps are included
  if (pl_orig.points[plsize - 1].timestamp > 0)
  {
    given_offset_time = true;
  }
  else
  {
    given_offset_time = false;
    memset(is_first, true, sizeof(is_first));
    double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * DEG_TO_RAD_COEFF;
    double yaw_end = yaw_first;
    int layer_first = pl_orig.points[0].ring;

    for (uint i = plsize - 1; i > 0; i--)
    {
      if (pl_orig.points[i].ring == layer_first)
      {
        yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * DEG_TO_RAD_COEFF;
        break;
      }
    }
  }

  double time_head = pl_orig.points[0].timestamp;

  if (feature_enabled)
  {
    // --- XT32 Feature Extraction Mode / XT32 特征提取模式 ---
    for (int i = 0; i < num_scan_lines_; i++)
    {
      ring_point_buffer_[i].clear();
      ring_point_buffer_[i].reserve(plsize);
    }

    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      int layer = pl_orig.points[i].ring;
      if (layer >= num_scan_lines_) continue;

      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = pl_orig.points[i].timestamp / 1000.0;  // ms

      if (!given_offset_time)
      {
        double yaw_angle = atan2(added_pt.y, added_pt.x) * RAD_TO_DEG_COEFF;

        if (is_first[layer])
        {
          yaw_fp[layer] = yaw_angle;
          is_first[layer] = false;
          added_pt.curvature = 0.0;
          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
          continue;
        }

        if (yaw_angle <= yaw_fp[layer])
        {
          added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
        }
        else
        {
          added_pt.curvature = (yaw_fp[layer] - yaw_angle + FULL_ROTATION_DEG) / omega_l;
        }

        if (added_pt.curvature < time_last[layer])
          added_pt.curvature += FULL_ROTATION_DEG / omega_l;

        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
      }

      ring_point_buffer_[layer].points.push_back(added_pt);
    }

    for (int j = 0; j < num_scan_lines_; j++)
    {
      PointCloudXYZI &current_ring = ring_point_buffer_[j];
      int linesize = current_ring.size();
      if (linesize < 2) continue;

      vector<orgtype> &ring_features = point_features_per_ring_[j];
      ring_features.clear();
      ring_features.resize(linesize);
      linesize--;

      for (uint i = 0; i < linesize; i++)
      {
        ring_features[i].range = sqrt(current_ring[i].x * current_ring[i].x + current_ring[i].y * current_ring[i].y);
        vector_x_ = current_ring[i].x - current_ring[i + 1].x;
        vector_y_ = current_ring[i].y - current_ring[i + 1].y;
        vector_z_ = current_ring[i].z - current_ring[i + 1].z;
        ring_features[i].dista = vector_x_ * vector_x_ + vector_y_ * vector_y_ + vector_z_ * vector_z_;
      }
      ring_features[linesize].range = sqrt(current_ring[linesize].x * current_ring[linesize].x + current_ring[linesize].y * current_ring[linesize].y);
      give_feature(current_ring, ring_features);
    }
  }
  else
  {
    // --- XT32 Non-Feature Mode / XT32 非特征提取模式 ---
    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;

      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;

      if (i % point_filter_num == 0)
      {
        if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_distance_squared_)
        {
          surface_points_.points.push_back(added_pt);
        }
      }
    }
  }
}

/**
 * @brief Robosense（速腾聚创）处理器 / Robosense handler
 *
 * @param msg ROS PointCloud2 消息 / ROS PointCloud2 message
 *
 * @note Robosense 特点 / Robosense characteristics:
 *       - 自带高精度 timestamp 字段 / Has high-precision timestamp field
 *       - 需要 NaN 过滤 / Requires NaN filtering
 *       - 按时间排序输出 / Outputs sorted by time
 */
void Preprocess::robosense_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  surface_points_.clear();

  pcl::PointCloud<robosense_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.size();
  surface_points_.reserve(plsize);

  double time_head = pl_orig.points[0].timestamp;

  for (int i = 0; i < plsize; ++i)
  {
    if (i % point_filter_num != 0) continue;

    const auto& pt = pl_orig.points[i];
    const double x = pt.x, y = pt.y, z = pt.z;
    const double dist_sqr = x * x + y * y + z * z;

    // 有效性检查：距离 + NaN过滤 / Validity check: distance + NaN filtering
    const bool is_valid = (dist_sqr >= blind_distance_squared_) && !std::isnan(x) && !std::isnan(y) && !std::isnan(z);
    if (!is_valid) continue;

    PointType added_pt;
    added_pt.normal_x = 0;
    added_pt.normal_y = 0;
    added_pt.normal_z = 0;
    added_pt.x = pt.x;
    added_pt.y = pt.y;
    added_pt.z = pt.z;
    added_pt.intensity = pt.intensity;

    // 相对时间 (ms) / Relative time (ms)
    added_pt.curvature = (pt.timestamp - time_head) * 1000.0;
    surface_points_.points.push_back(added_pt);
  }

  // 按时间排序 / Sort by time
  std::sort(surface_points_.points.begin(), surface_points_.points.end(), [](const PointType &a, const PointType &b) {
    return a.curvature < b.curvature;
  });
}

// ============================================================================
// Core Feature Extraction Algorithm / 核心特征提取算法
// ============================================================================

/**
 * @brief 核心功能：LOAM风格特征提取 / Core Functionality: LOAM-style Feature Extraction
 *
 * 特征提取四步流程 / Four-step Feature Extraction Pipeline:
 *
 * Step 1: 平面识别 / Plane Identification
 *   - 使用滑动窗口检测平面点 / Use sliding window to detect planar points
 *   - 判据：点到平面距离 < 阈值 / Criterion: point-to-plane distance < threshold
 *   - 标记：Real_Plane（确定平面）, Poss_Plane（可能平面）, Edge_Plane（平面边缘）
 *
 * Step 2: 边缘跳变检测 / Edge Jump Detection
 *   - 检测深度突变 / Detect depth discontinuities
 *   - 分类：180°跳变、遮挡边缘、盲区跳变、无穷远跳变
 *           180° jump, occlusion edge, blind zone jump, infinity jump
 *   - 识别细线特征（Wire）/ Identify wire features
 *
 * Step 3: 小平面提取 / Small Plane Extraction
 *   - 提取小尺度平面特征 / Extract small-scale planar features
 *   - 基于局部平滑度和距离均匀性 / Based on local smoothness and distance uniformity
 *
 * Step 4: 降采样与输出 / Downsampling and Output
 *   - 按 point_filter_num 降采样 / Downsample by point_filter_num
 *   - 分类输出：surface_points_（平面点）, corner_points_（边缘点）
 *               Output: surface_points_ (planar points), corner_points_ (edge points)
 *
 * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
 * @param ring_features 当前扫描线的特征信息 / Feature information of current scan line
 */
void Preprocess::give_feature(pcl::PointCloud<PointType> &current_ring, vector<orgtype> &ring_features)
{
  int plsize = current_ring.size();
  int plsize2;

  if (plsize == 0)
  {
    printf("something wrong\n");
    return;
  }

  uint head = 0;

  // 跳过盲区点 / Skip blind zone points
  while (ring_features[head].range < blind_distance_squared_)
  {
    head++;
  }

  // ============================================================================
  // Step 1: Plane Identification / 平面识别
  // ============================================================================
  plsize2 = (plsize > group_size) ? (plsize - group_size) : 0;

  Eigen::Vector3d curr_direct(Eigen::Vector3d::Zero());
  Eigen::Vector3d last_direct(Eigen::Vector3d::Zero());

  uint i_nex = 0, i2;
  uint last_i = 0;
  uint last_i_nex = 0;
  int last_state = 0;
  int plane_type;

  // 遍历点云，以group_size为窗口判断是否共面 / Traverse point cloud with group_size window to detect coplanarity
  for (uint i = head; i < plsize2; i++)
  {
    if (ring_features[i].range < blind_distance_squared_) { continue; }

    i2 = i;

    // 调用 plane_judge 判断是否为平面 / Call plane_judge to determine if planar
    // 返回值 / Return values:
    //   1 - 平面 / planar
    //   0 - 非平面 / non-planar
    //   2 - 包含无效点 / contains invalid points
    plane_type = plane_judge(current_ring, ring_features, i, i_nex, curr_direct);

    if (plane_type == 1)
    {
      // 标记当前段内的点为平面点 / Mark points in current segment as planar
      for (uint j = i; j <= i_nex; j++)
      {
        if (j != i && j != i_nex)
        {
          ring_features[j].ftype = Real_Plane;  // 确定的平面 / Confirmed plane
        }
        else
        {
          ring_features[j].ftype = Poss_Plane;  // 两端可能是过渡 / Endpoints might be transitional
        }
      }

      // 如果上一段也是平面，且法向量变化不大，或者方向相反（共线），可以连接
      // If previous segment is also planar and normal vectors are similar or opposite (collinear), can connect
      // 这里主要用于标记平面间的连接点 / Used mainly to mark connection points between planes
      if (last_state == 1 && last_direct.norm() > 0.1)
      {
        double mod = last_direct.transpose() * curr_direct;

        // 两个平面夹角较大，交界处为Edge_Plane / Large angle between planes, boundary is Edge_Plane
        if (mod > -0.707 && mod < 0.707)
        {
          ring_features[i].ftype = Edge_Plane;
        }
        else
        {
          ring_features[i].ftype = Real_Plane;
        }
      }

      i = i_nex - 1;  // 跳过已处理的段 / Skip processed segment
      last_state = 1;
    }
    else  // 不是平面 / Not planar
    {
      i = i_nex;
      last_state = 0;
    }

    last_i = i2;
    last_i_nex = i_nex;
    last_direct = curr_direct;
  }

  // ============================================================================
  // Step 2: Edge Jump Detection / 边缘跳变检测
  // ============================================================================
  plsize2 = plsize > 3 ? plsize - 3 : 0;

  for (uint i = head + 3; i < plsize2; i++)
  {
    // 跳过盲区点和已经被标记为平面的点 / Skip blind zone points and already-marked planar points
    if (ring_features[i].range < blind_distance_squared_ || ring_features[i].ftype >= Real_Plane)
    {
      continue;
    }

    // 跳过距离间隔极小的点 / Skip points with extremely small spacing
    if (ring_features[i - 1].dista < 1e-16 || ring_features[i].dista < 1e-16)
    {
      continue;
    }

    Eigen::Vector3d vec_a(current_ring[i].x, current_ring[i].y, current_ring[i].z);
    Eigen::Vector3d vecs[2];  // 0: Prev, 1: Next

    // 检查前后两个点 / Check previous and next points
    for (int j = 0; j < 2; j++)
    {
      int direction_multiplier = -1;
      if (j == 1) { direction_multiplier = 1; }  // Prev (-1) or Next (+1)

      // 如果邻居在盲区 / If neighbor is in blind zone
      if (ring_features[i + direction_multiplier].range < blind_distance_squared_)
      {
        // 自身很远，邻居很近（盲区），判定为无穷远跳变
        // Current point is far, neighbor is close (blind zone), classified as infinity jump
        if (ring_features[i].range > inf_bound)
        {
          ring_features[i].edj[j] = Nr_inf;
        }
        else
        {
          ring_features[i].edj[j] = Nr_blind;
        }
        continue;
      }

      vecs[j] = Eigen::Vector3d(current_ring[i + direction_multiplier].x, current_ring[i + direction_multiplier].y, current_ring[i + direction_multiplier].z);
      vecs[j] = vecs[j] - vec_a;  // 差分向量 / Difference vector

      // 计算与前后点的夹角余弦值 / Calculate cosine of angle with neighboring points
      // 原理：cos(θ) = (a · b) / (|a| * |b|)
      // Rationale: cos(θ) = (a · b) / (|a| * |b|)
      ring_features[i].angle[j] = vec_a.dot(vecs[j]) / vec_a.norm() / vecs[j].norm();

      // 根据夹角判断跳变类型 / Classify jump type based on angle
      if (ring_features[i].angle[j] < jump_up_limit)
      {
        ring_features[i].edj[j] = Nr_180;  // 接近180度（背面）/ Near 180° (backside)
      }
      else if (ring_features[i].angle[j] > jump_down_limit)
      {
        ring_features[i].edj[j] = Nr_zero;  // 接近0度（遮挡边缘）/ Near 0° (occlusion edge)
      }
    }

    // 计算前后向量的夹角 / Calculate angle between previous and next vectors
    ring_features[i].intersect = vecs[Prev].dot(vecs[Next]) / vecs[Prev].norm() / vecs[Next].norm();

    // 判断是否为遮挡边缘 (Edge Jump) / Determine if it's an occlusion edge (Edge Jump)

    // 情况1：前正常，后跳变，且当前点距离远大于前一点
    // Case 1: Previous normal, next jump, and current point distance much larger than previous
    if (ring_features[i].edj[Prev] == Nr_nor && ring_features[i].edj[Next] == Nr_zero &&
        ring_features[i].dista > 0.0225 && ring_features[i].dista > 4 * ring_features[i - 1].dista)
    {
      if (ring_features[i].intersect > cos_160_degrees_)
      {
        if (edge_jump_judge(current_ring, ring_features, i, Prev))
        {
          ring_features[i].ftype = Edge_Jump;
        }
      }
    }
    // 情况2：前跳变，后正常
    // Case 2: Previous jump, next normal
    else if (ring_features[i].edj[Prev] == Nr_zero && ring_features[i].edj[Next] == Nr_nor &&
             ring_features[i - 1].dista > 0.0225 && ring_features[i - 1].dista > 4 * ring_features[i].dista)
    {
      if (ring_features[i].intersect > cos_160_degrees_)
      {
        if (edge_jump_judge(current_ring, ring_features, i, Next))
        {
          ring_features[i].ftype = Edge_Jump;
        }
      }
    }
    // 情况3：与无穷远点（盲区外深处）的跳变
    // Case 3: Jump with infinity point (far beyond blind zone)
    else if (ring_features[i].edj[Prev] == Nr_nor && ring_features[i].edj[Next] == Nr_inf)
    {
      if (edge_jump_judge(current_ring, ring_features, i, Prev))
      {
        ring_features[i].ftype = Edge_Jump;
      }
    }
    else if (ring_features[i].edj[Prev] == Nr_inf && ring_features[i].edj[Next] == Nr_nor)
    {
      if (edge_jump_judge(current_ring, ring_features, i, Next))
      {
        ring_features[i].ftype = Edge_Jump;
      }
    }
    // 情况4：前后都有跳变，可能是一根线
    // Case 4: Jumps on both sides, possibly a wire
    else if (ring_features[i].edj[Prev] > Nr_nor && ring_features[i].edj[Next] > Nr_nor)
    {
      if (ring_features[i].ftype == Nor)
      {
        ring_features[i].ftype = Wire;
      }
    }
  }

  // ============================================================================
  // Step 3: Small Plane Extraction / 小平面提取
  // ============================================================================
  plsize2 = plsize - 1;
  double ratio;

  for (uint i = head + 1; i < plsize2; i++)
  {
    if (ring_features[i].range < blind_distance_squared_ ||
        ring_features[i - 1].range < blind_distance_squared_ ||
        ring_features[i + 1].range < blind_distance_squared_)
    {
      continue;
    }

    if (ring_features[i - 1].dista < 1e-8 || ring_features[i].dista < 1e-8)
    {
      continue;
    }

    if (ring_features[i].ftype == Nor)
    {
      // 比较前后点距离比率 / Compare distance ratio with neighboring points
      if (ring_features[i - 1].dista > ring_features[i].dista)
      {
        ratio = ring_features[i - 1].dista / ring_features[i].dista;
      }
      else
      {
        ratio = ring_features[i].dista / ring_features[i - 1].dista;
      }

      // 如果夹角平缓且距离均匀，认为是平面的一部分
      // If angle is gentle and distances are uniform, consider as part of a plane
      if (ring_features[i].intersect < smallp_intersect && ratio < smallp_ratio)
      {
        if (ring_features[i - 1].ftype == Nor)
        {
          ring_features[i - 1].ftype = Real_Plane;
        }
        if (ring_features[i + 1].ftype == Nor)
        {
          ring_features[i + 1].ftype = Real_Plane;
        }
        ring_features[i].ftype = Real_Plane;
      }
    }
  }

  // ============================================================================
  // Step 4: Downsampling and Output / 降采样与输出
  // ============================================================================
  int last_surface = -1;

  for (uint j = head; j < plsize; j++)
  {
    // 聚合平面点：为了减少数据量，将相邻的平面点合并（降采样）
    // Aggregate planar points: Merge neighboring planar points to reduce data volume (downsampling)
    if (ring_features[j].ftype == Poss_Plane || ring_features[j].ftype == Real_Plane)
    {
      if (last_surface == -1)
      {
        last_surface = j;
      }

      // 按照 point_filter_num 进行降采样 / Downsample by point_filter_num
      if (j == uint(last_surface + point_filter_num - 1))
      {
        PointType ap;
        ap.x = current_ring[j].x;
        ap.y = current_ring[j].y;
        ap.z = current_ring[j].z;
        ap.curvature = current_ring[j].curvature;  // 继承时间戳 / Inherit timestamp
        surface_points_.push_back(ap);

        last_surface = -1;
      }
    }
    else
    {
      // 提取边缘点到 corner_points_ / Extract edge points to corner_points_
      if (ring_features[j].ftype == Edge_Jump || ring_features[j].ftype == Edge_Plane)
      {
        corner_points_.push_back(current_ring[j]);
      }

      // 如果之前积累了一段平面点但没凑够 filter_num，在这里求平均值作为一个点输出
      // If accumulated planar points didn't reach filter_num, output their average as one point
      if (last_surface != -1)
      {
        PointType ap;
        for (uint k = last_surface; k < j; k++)
        {
          ap.x += current_ring[k].x;
          ap.y += current_ring[k].y;
          ap.z += current_ring[k].z;
          ap.curvature += current_ring[k].curvature;
        }
        ap.x /= (j - last_surface);
        ap.y /= (j - last_surface);
        ap.z /= (j - last_surface);
        ap.curvature /= (j - last_surface);
        surface_points_.push_back(ap);
      }
      last_surface = -1;
    }
  }
}

// ============================================================================
// Utility Functions / 辅助工具函数
// ============================================================================

/**
 * @brief 发布ROS消息的辅助函数 / Helper function for publishing ROS messages
 *
 * @param pl 点云 / Point cloud
 * @param ct 时间戳 / Timestamp
 */
void Preprocess::pub_func(PointCloudXYZI &pl, const ros::Time &ct)
{
  pl.height = 1;
  pl.width = pl.size();
  sensor_msgs::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = "livox";
  output.header.stamp = ct;
}

/**
 * @brief 判断一组点是否构成平面 / Determine if a group of points forms a plane
 *
 * 算法原理 / Algorithm Principle:
 * 1. 计算基于距离的自适应阈值：距离越远，允许的波动越大
 *    Calculate distance-based adaptive threshold: farther distance allows larger variations
 * 2. 扩展窗口直到两点间距离超过阈值
 *    Extend window until distance between endpoints exceeds threshold
 * 3. 计算弦高（点到起点-终点连线的最大偏离）
 *    Calculate chord height (max deviation from start-end line)
 * 4. 检查点间距的均匀性
 *    Check uniformity of inter-point distances
 *
 * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
 * @param ring_features 当前扫描线的特征信息 / Feature information of current scan line
 * @param i_cur 当前起始点索引 / Current starting point index
 * @param i_nex 输出的终止点索引（引用）/ Output ending point index (reference)
 * @param curr_direct 输出的平面法向量（引用）/ Output plane normal vector (reference)
 *
 * @return 1-平面 / planar, 0-非平面 / non-planar, 2-包含无效点 / contains invalid points
 */
int Preprocess::plane_judge(const PointCloudXYZI &current_ring, vector<orgtype> &ring_features, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct)
{
  // 计算基于距离的自适应阈值：距离越远，允许的波动越大
  // Calculate distance-based adaptive threshold: farther distance allows larger variations
  // 公式 / Formula: threshold = scale_factor * range + offset
  // 原理：远距离点误差更大，需要更宽松的阈值 / Rationale: farther points have larger errors, need looser thresholds
  double group_dis = distance_scale_factor_ * ring_features[i_cur].range + distance_offset_;
  group_dis = group_dis * group_dis;  // 平方 / Squared

  double two_dis;
  vector<double> disarr;
  disarr.reserve(20);

  // 预先加载一部分点到disarr / Pre-load some points into disarr
  for (i_nex = i_cur; i_nex < i_cur + group_size; i_nex++)
  {
    if (ring_features[i_nex].range < blind_distance_squared_)
    {
      curr_direct.setZero();
      return 2;  // 遇到无效点 / Encountered invalid point
    }
    disarr.push_back(ring_features[i_nex].dista);
  }

  // 扩展检查范围，直到两点间距离超过阈值 / Extend checking range until distance exceeds threshold
  for (;;)
  {
    if ((i_cur >= current_ring.size()) || (i_nex >= current_ring.size())) break;

    if (ring_features[i_nex].range < blind_distance_squared_)
    {
      curr_direct.setZero();
      return 2;
    }

    vector_x_ = current_ring[i_nex].x - current_ring[i_cur].x;
    vector_y_ = current_ring[i_nex].y - current_ring[i_cur].y;
    vector_z_ = current_ring[i_nex].z - current_ring[i_cur].z;
    two_dis = vector_x_ * vector_x_ + vector_y_ * vector_y_ + vector_z_ * vector_z_;

    if (two_dis >= group_dis) { break; }  // 距离过远，停止扩展 / Distance too far, stop extension

    disarr.push_back(ring_features[i_nex].dista);
    i_nex++;
  }

  // 计算这组点中，偏离起点-终点连线的最大距离（弦高）
  // Calculate maximum deviation from start-end line (chord height)
  // 原理：用叉积计算点到直线的距离 / Rationale: use cross product to calculate point-to-line distance
  double chord_height_squared = 0;
  double v1[3], v2[3];

  for (uint j = i_cur + 1; j < i_nex; j++)
  {
    if ((j >= current_ring.size()) || (i_cur >= current_ring.size())) break;

    v1[0] = current_ring[j].x - current_ring[i_cur].x;
    v1[1] = current_ring[j].y - current_ring[i_cur].y;
    v1[2] = current_ring[j].z - current_ring[i_cur].z;

    // 叉乘计算偏离方向 / Cross product to calculate deviation direction
    // v2 = v1 × (i_nex - i_cur)
    v2[0] = v1[1] * vector_z_ - vector_y_ * v1[2];
    v2[1] = v1[2] * vector_x_ - v1[0] * vector_z_;
    v2[2] = v1[0] * vector_y_ - vector_x_ * v1[1];

    double cross_product_magnitude = v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2];
    if (cross_product_magnitude > chord_height_squared)
    {
      chord_height_squared = cross_product_magnitude;
    }
  }

  // 判据1：最大弦高与端点距离的比值。如果弦高很小，说明点基本在一条直线上
  // Criterion 1: Ratio of max chord height to endpoint distance. Small chord height indicates points are nearly collinear
  // (端点距离平方 / 最大弦高) 必须 > point_to_line_ratio_threshold_
  // (squared endpoint distance / max chord height) must exceed point_to_line_ratio_threshold_
  if ((two_dis * two_dis / chord_height_squared) < point_to_line_ratio_threshold_)
  {
    curr_direct.setZero();
    return 0;  // 太弯曲，不是平面 / Too curved, not a plane
  }

  // 判据2：点间距的均匀性检查 / Criterion 2: Check uniformity of inter-point distances
  // 排序 disarr（冒泡排序）/ Sort disarr (bubble sort)
  uint disarrsize = disarr.size();
  for (uint j = 0; j < disarrsize - 1; j++)
  {
    for (uint k = j + 1; k < disarrsize; k++)
    {
      if (disarr[j] < disarr[k])
      {
        chord_height_squared = disarr[j];
        disarr[j] = disarr[k];
        disarr[k] = chord_height_squared;
      }
    }
  }

  if (disarr[disarr.size() - 2] < 1e-16)
  {
    curr_direct.setZero();
    return 0;
  }

  // 针对Livox AVIA和其他雷达使用不同的均匀性阈值
  // Use different uniformity thresholds for Livox AVIA and other LiDARs
  if (lidar_type == AVIA)
  {
    double dismax_mid = disarr[0] / disarr[disarrsize / 2];
    double dismid_min = disarr[disarrsize / 2] / disarr[disarrsize - 2];

    if (dismax_mid >= limit_maxmid || dismid_min >= limit_midmin)
    {
      curr_direct.setZero();
      return 0;
    }
  }
  else
  {
    double dismax_min = disarr[0] / disarr[disarrsize - 2];
    if (dismax_min >= limit_maxmin)
    {
      curr_direct.setZero();
      return 0;
    }
  }

  // 如果通过所有检查，计算这组点构成的向量方向（即平面法向量）
  // If all checks pass, calculate vector direction formed by these points (plane normal)
  curr_direct << vector_x_, vector_y_, vector_z_;
  curr_direct.normalize();
  return 1;  // 是平面 / Is a plane
}

/**
 * @brief 边缘跳变辅助检查 / Edge jump auxiliary check
 *
 * 功能 / Functionality:
 * - 检查邻域点是否有效 / Check if neighboring points are valid
 * - 比较两侧点的间距变化 / Compare spacing changes on both sides
 * - 判断是否为真实的物体边缘 / Determine if it's a real object edge
 *
 * @param current_ring 当前扫描线的点云 / Point cloud of current scan line
 * @param ring_features 当前扫描线的特征信息 / Feature information of current scan line
 * @param i 当前点索引 / Current point index
 * @param nor_dir 检查方向（Prev或Next）/ Check direction (Prev or Next)
 *
 * @return true-是边缘跳变 / is edge jump, false-不是 / is not
 */
bool Preprocess::edge_jump_judge(const PointCloudXYZI &current_ring, vector<orgtype> &ring_features, uint i, Surround nor_dir)
{
  // 检查邻域点是否有效 / Check if neighboring points are valid
  if (nor_dir == 0)
  {
    if (ring_features[i - 1].range < blind_distance_squared_ || ring_features[i - 2].range < blind_distance_squared_)
    {
      return false;
    }
  }
  else if (nor_dir == 1)
  {
    if (ring_features[i + 1].range < blind_distance_squared_ || ring_features[i + 2].range < blind_distance_squared_)
    {
      return false;
    }
  }

  // 获取两侧点的间距 / Get spacing on both sides
  // 索引计算比较复杂，根据 nor_dir 确定方向
  // Index calculation is complex, direction determined by nor_dir
  double d1 = ring_features[i + nor_dir - 1].dista;
  double d2 = ring_features[i + 3 * nor_dir - 2].dista;
  double d;

  if (d1 < d2)
  {
    d = d1;
    d1 = d2;
    d2 = d;
  }

  d1 = sqrt(d1);
  d2 = sqrt(d2);

  // 如果间距变化过大，可能不是简单的物体边缘，或者是噪声
  // If spacing change is too large, might not be a simple object edge, or could be noise
  // 判据：d1 必须 < edge_distance_ratio_ * d2 且 (d1 - d2) 必须 < edge_distance_diff_
  // Criterion: d1 must be < edge_distance_ratio_ * d2 and (d1 - d2) must be < edge_distance_diff_
  if (d1 > edge_distance_ratio_ * d2 || (d1 - d2) > edge_distance_diff_)
  {
    return false;
  }

  return true;
}