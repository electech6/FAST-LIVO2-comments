/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef PREPROCESS_H_
#define PREPROCESS_H_

#include "common_lib.h"
#include <livox_ros_driver/CustomMsg.h>
#include <pcl_conversions/pcl_conversions.h>

using namespace std;

// 宏定义：判断数值是否有效,用于判断某些非法值
#define IS_VALID(a) ((abs(a) > 1e8) ? true : false)

// 激光雷达点的特征类型枚举
enum LiDARFeature
{
  Nor,        // 0: 普通点
  Poss_Plane, // 1: 可能的平面点
  Real_Plane, // 2: 确定的平面点
  Edge_Jump,  // 3: 跳变边缘点（深度发生剧烈变化的地方，如遮挡边缘）
  Edge_Plane, // 4: 平面边缘点（平面上的边缘）
  Wire,       // 5: 细线（如电线）
  ZeroPoint   // 6: 零点（无效点）
};

// 前一个点或后一个点
enum Surround
{
  Prev, // 前一个
  Next  // 后一个
};

// 边缘跳变类型枚举
enum E_jump
{
  Nr_nor,   // 正常
  Nr_zero,  // 零跳变
  Nr_180,   // 180度跳变
  Nr_inf,   // 无穷远跳变（深度突变）
  Nr_blind  // 盲区
};

// 点云信息结构体，在后续特征提取过程中使用
struct orgtype
{
  double range;      // xy平面下距离lidar系中心的距离，line171中是平方距离 avia_handler函数中有用
  double dista;      // 该点与相邻点的距离间隔，line175行是平方距离，avia_handler函数中有用
  double angle[2];   // 不同点之间夹角余弦值，line 838行
  double intersect;  // 交叉角度
  E_jump edj[2];     // 前后方向的边缘跳变类型
  LiDARFeature ftype; // 最终判定的特征类型
  
  orgtype()
  {
    range = 0;
    edj[Prev] = Nr_nor;
    edj[Next] = Nr_nor;
    ftype = Nor;
    intersect = 2;
  }
};

// ==========================================
// 不同品牌激光雷达的自定义点云结构体定义
// 用于适配各厂商驱动输出的特定字段（如ring, time, intensity格式等）
// ==========================================

/*** Velodyne (机械式雷达) ***/
namespace velodyne_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D; // x, y, z, padding
  float intensity;
  float time;      // 相对时间
  std::uint16_t ring; // 线束ID
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(float, time, time)(std::uint16_t, ring, ring))

/*** Ouster (数字式雷达) ***/
namespace ouster_ros
{
struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  std::uint32_t t; // 时间戳（通常是纳秒）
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

/*** Hesai XT32 (禾赛) ***/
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

/*** Hesai Pandar128 ***/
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

/*** Robosense (速腾聚创) ***/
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


// ==========================================
// 预处理类 Preprocess
// ==========================================
class Preprocess
{
public:
  // 构造函数与析构函数
  Preprocess();
  ~Preprocess();

  // 处理Livox自定义消息的入口
  void process(const livox_ros_driver::CustomMsg::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out);
  // 处理标准PointCloud2消息的入口（Velodyne, Ouster, Robosense等）
  void process(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out);
  
  // 设置预处理参数：是否提取特征、雷达类型、盲区距离、降采样倍率
  void set(bool feat_en, int lid_type, double bld, int pfilt_num);

  // 点云容器
  PointCloudXYZI pl_full, pl_corn, pl_surf; // 分别存储：完整点云、角点点云、平面点云
  PointCloudXYZI pl_buff[128]; // 缓存数组，用于按线束（ring）存储点云，最大支持128线
  vector<orgtype> typess[128]; // 对应每条线的特征信息,数组定义,128维数组 每个元素是vector<orgtype>, 近似于 vector<vector<orgtype>> typess;
  
  int lidar_type;       // 雷达类型枚举
  int point_filter_num; // 降采样跳过的点数（例如1表示不降采样，2表示每2个取1个）
  int N_SCANS;          // 扫描线数
  
  double blind, blind_sqr; // 最小探测距离及其平方（盲区）
  bool feature_enabled;    // 是否启用特征提取（平面/边缘检测）
  bool given_offset_time;  // 输入点云是否已包含精确的时间偏移信息
  
  ros::Publisher pub_full, pub_surf, pub_corn; // ROS发布器（调试用）

private:
  // 各类雷达的具体处理函数
  void avia_handler(const livox_ros_driver::CustomMsg::ConstPtr &msg);
  void oust64_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void velodyne_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void xt32_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void Pandar128_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void robosense_handler(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void l515_handler(const sensor_msgs::PointCloud2::ConstPtr &msg); // Realsense L515
  
  // 核心特征提取函数：对一条扫描线上的点进行特征分类
  void give_feature(PointCloudXYZI &pl, vector<orgtype> &types);
  
  // 发布辅助函数
  void pub_func(PointCloudXYZI &pl, const ros::Time &ct);
  
  // 判断一组点是否构成平面
  int plane_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, uint &i_nex, Eigen::Vector3d &curr_direct);
  
  // 判断是否为小平面
  bool small_plane(const PointCloudXYZI &pl, vector<orgtype> &types, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct);
  
  // 判断是否为深度跳变的边缘（如物体边缘）
  bool edge_jump_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, Surround nor_dir);

  // 特征提取算法参数
  int group_size;         // 判断平面的最小点数
  double disA, disB, inf_bound; // 距离参数
  double limit_maxmid, limit_midmin, limit_maxmin; // 平面判断的阈值
  double p2l_ratio;       // 点到直线距离比率阈值
  double jump_up_limit, jump_down_limit; // 跳变角度阈值
  double cos160;          // 160度余弦值
  double edgea, edgeb;    // 边缘判断参数
  double smallp_intersect, smallp_ratio; // 小平面判断参数
  double vx, vy, vz;      // 临时变量：向量分量
};
typedef std::shared_ptr<Preprocess> PreprocessPtr;

#endif // PREPROCESS_H_