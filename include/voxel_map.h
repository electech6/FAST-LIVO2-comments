/* 
FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

本文件：voxel_map.h
作用：体素地图(Plane-based Voxel Octree Map)的数据结构与管理器声明
核心思想：
- 将空间按 voxel(体素)划分，每个体素维护一个 Octree 节点(VoxelOctoTree)。
- 每个节点尝试拟合局部平面(VoxelPlane)。若平面不成立，则继续细分成8个子体素。
- 匹配时：对每个点在对应体素(或其子节点)里寻找平面约束 -> 构建点到平面残差(PointToPlane) -> EKF/迭代更新位姿。
*/

#ifndef VOXEL_MAP_H_
#define VOXEL_MAP_H_

#include "common_lib.h"
#include <Eigen/Dense>
#include <fstream>
#include <math.h>
#include <mutex>
#include <omp.h>
#include <pcl/common/io.h>
#include <ros/ros.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

/**
 * Hash 相关：
 * VOXEL_LOCATION 会作为 unordered_map 的 key。
 * 这里用大素数做哈希滚动，配合取模避免溢出(但仍可能产生碰撞，unordered_map会处理)。
 */
#define VOXELMAP_HASH_P 116101
#define VOXELMAP_MAX_N 10000000000

/// 用于给每个平面分配一个全局 id（发布可视化Marker时用）
static int voxel_plane_id = 0;

/**
 * @brief VoxelMap 的参数配置（从 ros param 读取）
 */
typedef struct VoxelMapConfig
{
  // voxel/树相关
  double max_voxel_size_;              ///< 根体素边长（单位：m）
  int max_layer_;                      ///< Octree 最大层数（0层为根；越大越细）
  int max_iterations_;                 ///< 位姿估计迭代次数（EKF迭代/高斯牛顿风格）
  std::vector<int> layer_init_num_;    ///< 每层触发初始化(拟合)所需的最少点数阈值
  int max_points_num_;                 ///< 单个体素/节点最多存多少点（超过后停止更新以控内存/时间）
  double planner_threshold_;           ///< 平面判定阈值：最小特征值 < threshold 则认为平面
  double beam_err_;                    ///< 水平/角度测量噪声参数（用于点协方差估计）
  double dept_err_;                    ///< 深度/距离测量噪声参数（用于点协方差估计）
  double sigma_num_;                   ///< 残差门限倍数：|d| < sigma_num * sqrt(sigma_l) 才接受
  bool is_pub_plane_map_;              ///< 是否发布平面Marker（可视化）

  // local map sliding（局部地图滑窗：控制 map 尺寸，避免无限增长）
  double sliding_thresh;               ///< 每移动超过该距离才触发一次滑窗清理（m）
  bool map_sliding_en;                 ///< 是否启用滑窗
  int half_map_size;                   ///< 以当前体素为中心，保留 [x±half_map_size] 范围内体素
} VoxelMapConfig;

/**
 * @brief 单个点与平面匹配后形成的“点到平面约束”
 * 用于构建残差和 Jacobian，进入 EKF 更新
 */
typedef struct PointToPlane
{
  Eigen::Vector3d point_b_;            ///< 点在 body(LiDAR/IMU)坐标系下（用于 Jacobian）
  Eigen::Vector3d point_w_;            ///< 点在 world 坐标系下（用于算距离、查体素等）
  Eigen::Vector3d normal_;             ///< 匹配平面的法向
  Eigen::Vector3d center_;             ///< 匹配平面的中心(体素内点均值)
  Eigen::Matrix<double, 6, 6> plane_var_; ///< 平面参数的不确定性（由点协方差传播而来）
  M3D body_cov_;                       ///< 点在 body 系下的协方差（测量噪声模型）
  int layer_;                          ///< 该平面来自哪一层体素（越深越局部）
  double d_;                           ///< 平面参数 d（平面方程 n^T x + d = 0）
  double eigen_value_;                 ///< 可用于记录特征值指标（此处未见使用）
  bool is_valid_;                      ///< 可用于标记有效性（此处未见使用）
  float dis_to_plane_;                 ///< 点到平面的有符号距离(或残差)：n^T p + d
} PointToPlane;

/**
 * @brief 体素内的平面模型
 * 由该节点收集的点集合拟合得到：
 * - center_: 点均值
 * - covariance_: 点云协方差
 * - normal_: 最小特征值对应的特征向量（平面法向）
 * - plane_var_: 平面不确定性（用于 R 计算）
 */
typedef struct VoxelPlane
{
  Eigen::Vector3d center_;
  Eigen::Vector3d normal_;
  Eigen::Vector3d y_normal_;           ///< 中间特征向量（构造可视化姿态）
  Eigen::Vector3d x_normal_;           ///< 最大特征向量（构造可视化姿态）
  Eigen::Matrix3d covariance_;         ///< 点云协方差
  Eigen::Matrix<double, 6, 6> plane_var_; ///< 平面参数方差（用于残差方差sigma_l）

  float radius_ = 0;                   ///< 平面范围/尺度（用最大特征值估计）
  float min_eigen_value_ = 1;
  float mid_eigen_value_ = 1;
  float max_eigen_value_ = 1;
  float d_ = 0;                        ///< 平面 d
  int points_size_ = 0;
  bool is_plane_ = false;              ///< 是否被判定为平面
  bool is_init_ = false;               ///< 是否初始化过（用于分配id）
  int id_ = 0;                         ///< 可视化Marker id
  bool is_update_ = false;             ///< 是否更新过（发布时筛选）

  VoxelPlane()
  {
    plane_var_ = Eigen::Matrix<double, 6, 6>::Zero();
    covariance_ = Eigen::Matrix3d::Zero();
    center_ = Eigen::Vector3d::Zero();
    normal_ = Eigen::Vector3d::Zero();
  }
} VoxelPlane;

/**
 * @brief 体素位置（离散网格坐标）
 * x,y,z 是体素格子索引，不是米
 */
class VOXEL_LOCATION
{
public:
  int64_t x, y, z;

  VOXEL_LOCATION(int64_t vx = 0, int64_t vy = 0, int64_t vz = 0) : x(vx), y(vy), z(vz) {}

  bool operator==(const VOXEL_LOCATION &other) const { return (x == other.x && y == other.y && z == other.z); }
};

/**
 * @brief 让 VOXEL_LOCATION 可以作为 unordered_map 的 key
 */
namespace std
{
template <> struct hash<VOXEL_LOCATION>
{
  int64_t operator()(const VOXEL_LOCATION &s) const
  {
    // 将 (x,y,z) 混合成一个 int64_t hash 值
    return ((((s.z) * VOXELMAP_HASH_P) % VOXELMAP_MAX_N + (s.y)) * VOXELMAP_HASH_P) % VOXELMAP_MAX_N + (s.x);
  }
};
} // namespace std

/**
 * @brief 下采样点结构（本文件里没直接使用，可用于统计/聚类）
 */
struct DS_POINT
{
  float xyz[3];
  float intensity;
  int count = 0;
};

/**
 * @brief 计算点在 body 坐标系下的测量协方差（由量测噪声模型推导）
 * @param pb 点坐标（body系）
 * @param range_inc 距离噪声（dept_err_）
 * @param degree_inc 角度噪声（beam_err_，单位：deg）
 * @param cov 输出 3x3 协方差
 */
void calcBodyCov(Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &cov);

/**
 * @brief Octree 节点：一个体素（可递归细分）
 *
 * 每个节点维护：
 * - temp_points_：缓存点（带协方差 pointWithVar）
 * - plane_ptr_：该节点拟合得到的平面（若 is_plane_=true）
 * - leaves_[8]：子节点
 *
 * octo_state_:
 * - 0: 该节点是“叶子/终止”（可能是平面，也可能是到最大层不再细分）
 * - 1: 该节点继续细分
 */
class VoxelOctoTree
{
public:
  VoxelOctoTree() = default;

  std::vector<pointWithVar> temp_points_; ///< 该节点累计的点集合（用于拟合平面/更新平面）
  VoxelPlane *plane_ptr_;                ///< 当前节点的平面模型
  int layer_;                            ///< 当前层数（根=0）
  int octo_state_;                       ///< 0终止/1继续细分
  VoxelOctoTree *leaves_[8];             ///< 8个子体素

  double voxel_center_[3];               ///< 当前体素中心（米）
  std::vector<int> layer_init_num_;      ///< 每层初始化点数阈值
  float quater_length_;                  ///< 体素“半边长的一半”？（代码里用作中心偏移量，等价 voxel_size/4 在根层）
  float planer_threshold_;               ///< 平面阈值
  int points_size_threshold_;            ///< 初始化平面所需最少点数（本层的 layer_init_num_[layer]）
  int update_size_threshold_;            ///< 累积多少新点就重新拟合一次平面（默认5）
  int max_points_num_;                   ///< 点数达到后停止更新（控内存/速度）
  int max_layer_;                        ///< 最大层数
  int new_points_;                       ///< 自上次拟合以来新增点数
  bool init_octo_;                       ///< 是否已经初始化过（是否做过 init_octo_tree）
  bool update_enable_;                   ///< 是否允许继续更新（点太多会关闭）

  VoxelOctoTree(int max_layer, int layer, int points_size_threshold, int max_points_num, float planer_threshold)
      : max_layer_(max_layer), layer_(layer), points_size_threshold_(points_size_threshold),
        max_points_num_(max_points_num), planer_threshold_(planer_threshold)
  {
    temp_points_.clear();
    octo_state_ = 0;
    new_points_ = 0;
    update_size_threshold_ = 5;
    init_octo_ = false;
    update_enable_ = true;

    for (int i = 0; i < 8; i++) leaves_[i] = nullptr;

    plane_ptr_ = new VoxelPlane;
  }

  ~VoxelOctoTree()
  {
    for (int i = 0; i < 8; i++) delete leaves_[i];
    delete plane_ptr_;
  }

  /// 用当前点集合拟合平面并计算平面方差等
  void init_plane(const std::vector<pointWithVar> &points, VoxelPlane *plane);

  /// 初始化当前节点：点数够则拟合平面；若不平面则继续细分
  void init_octo_tree();

  /// 将当前节点的点分配到8个子节点，并对各子节点尝试拟合/继续细分
  void cut_octo_tree();

  /// 插入一个新点并根据状态决定：更新平面/下钻到子节点/停止更新
  void UpdateOctoTree(const pointWithVar &pv);

  /// 在Octree中查找与某个世界点对应的最合适叶节点（用于匹配）
  VoxelOctoTree *find_correspond(Eigen::Vector3d pw);

  /// 插入点但不立即更新（用于构建阶段；返回最终插入的节点）
  VoxelOctoTree *Insert(const pointWithVar &pv);
};

/// 从 ros param 加载 voxel map 配置
void loadVoxelConfig(ros::NodeHandle &nh, VoxelMapConfig &voxel_config);

/**
 * @brief VoxelMapManager：体素地图的管理器
 * 功能包括：
 * - BuildVoxelMap：用第一帧/初始帧建立体素Octree地图
 * - StateEstimation：根据当前帧点与地图平面残差进行状态更新（迭代EKF）
 * - UpdateVoxelMap：把当前帧点增量更新进地图
 * - pubVoxelMap：发布平面Marker可视化
 * - mapSliding：局部地图滑动窗口，删除远处体素释放内存
 */
class VoxelMapManager
{
public:
  VoxelMapManager() = default;

  VoxelMapConfig config_setting_;
  int current_frame_id_ = 0;

  ros::Publisher voxel_map_pub_; ///< 发布平面Marker（/planes）
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> voxel_map_;

  // 当前帧相关点云（由上层传入）
  PointCloudXYZI::Ptr feats_undistort_;
  PointCloudXYZI::Ptr feats_down_body_;
  PointCloudXYZI::Ptr feats_down_world_;

  // 外参：body(LiDAR) -> IMU(或统一body) / 或者 LiDAR->IMU（由上层设置）
  M3D extR_;
  V3D extT_;

  // 统计耗时
  float build_residual_time, ekf_time;
  float ave_build_residual_time = 0.0;
  float ave_ekf_time = 0.0;
  int scan_count = 0;

  StatesGroup state_;     ///< 当前估计状态（会被 StateEstimation 更新）
  V3D position_last_;     ///< 记录上次位置（用于滑窗/统计）

  V3D last_slide_position = {0,0,0}; ///< 上次触发滑窗的位置

  geometry_msgs::Quaternion geoQuat_;

  int feats_down_size_;                     ///< 当前帧下采样点数
  int effct_feat_num_;                      ///< 有效匹配点数（通过门限筛选后）
  std::vector<M3D> cross_mat_list_;         ///< 每个点的叉乘矩阵 [p]x（用于Jacobian）
  std::vector<M3D> body_cov_list_;          ///< 每个点在body系下的协方差
  std::vector<pointWithVar> pv_list_;       ///< 当前帧每个点及其传播后的协方差
  std::vector<PointToPlane> ptpl_list_;     ///< 点到平面匹配列表（用于构建残差/H）

  VoxelMapManager(VoxelMapConfig &config_setting, std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &voxel_map)
      : config_setting_(config_setting), voxel_map_(voxel_map)
  {
    current_frame_id_ = 0;
    feats_undistort_.reset(new PointCloudXYZI());
    feats_down_body_.reset(new PointCloudXYZI());
    feats_down_world_.reset(new PointCloudXYZI());
  };

  /**
   * @brief LIO 核心：建立点到平面约束 -> 迭代EKF更新 state_
   * @param state_propagat 预测状态（来自 IMU propagation），用于残差构建/初值
   */
  void StateEstimation(StatesGroup &state_propagat);

  /// 将 input_cloud 从 body 转到 world（rot/t为 state 的位姿；同时应用 extR_/extT_）
  void TransformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t,
                      const PointCloudXYZI::Ptr &input_cloud,
                      pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud);

  /// 根据当前 feats_down_world_ 建立初始体素地图（通常只调用一次）
  void BuildVoxelMap();

  /// 仅用于可视化：从体素位置给一个伪彩色（与实际纹理无关）
  V3F RGBFromVoxel(const V3D &input_point);

  /// 将当前帧点增量更新到 voxel_map_（每个点落到一个体素节点，更新其平面/继续细分）
  void UpdateVoxelMap(const std::vector<pointWithVar> &input_points);

  /**
   * @brief 并行构建点到平面残差列表（OMP）
   * 输入：pv_list（点及协方差）
   * 输出：ptpl_list（有效的点到平面匹配）
   */
  void BuildResidualListOMP(std::vector<pointWithVar> &pv_list, std::vector<PointToPlane> &ptpl_list);

  /**
   * @brief 为单个点递归在 Octree 中寻找可用平面并构建残差
   * 逻辑：
   * - 若当前节点是平面：计算点到平面距离、sigma_l，做门限判断，成功则写 single_ptpl
   * - 若不是平面且未到最大层：递归遍历子节点
   */
  void build_single_residual(pointWithVar &pv, const VoxelOctoTree *current_octo,
                             const int current_layer, bool &is_sucess, double &prob,
                             PointToPlane &single_ptpl);

  /// 发布体素平面Marker
  void pubVoxelMap();

  /// 局部地图滑窗：删除范围外体素，释放内存
  void mapSliding();

  /// 删除指定范围外的体素节点（root voxels）
  void clearMemOutOfMap(const int& x_max,const int& x_min,
                        const int& y_max,const int& y_min,
                        const int& z_max,const int& z_min );

private:
  /// 遍历 octree，收集被更新过的平面用于发布
  void GetUpdatePlane(const VoxelOctoTree *current_octo, const int pub_max_voxel_layer,
                      std::vector<VoxelPlane> &plane_list);

  /// 发布一个平面Marker（用椭圆柱体表示局部平面形状）
  void pubSinglePlane(visualization_msgs::MarkerArray &plane_pub, const std::string plane_ns,
                      const VoxelPlane &single_plane, const float alpha,
                      const Eigen::Vector3d rgb);

  /// 根据三正交轴向量构造 quaternion（用于Marker姿态）
  void CalcVectQuation(const Eigen::Vector3d &x_vec, const Eigen::Vector3d &y_vec,
                       const Eigen::Vector3d &z_vec, geometry_msgs::Quaternion &q);

  /// Jet colormap：将 [vmin,vmax] 映射为RGB
  void mapJet(double v, double vmin, double vmax, uint8_t &r, uint8_t &g, uint8_t &b);
};

typedef std::shared_ptr<VoxelMapManager> VoxelMapManagerPtr;

#endif // VOXEL_MAP_H_