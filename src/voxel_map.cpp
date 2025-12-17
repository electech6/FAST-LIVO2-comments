/* 
FAST-LIVO2: voxel_map.cpp
实现：
- 点协方差模型 calcBodyCov
- Octree节点：平面拟合/细分/更新/查找
- VoxelMapManager：状态估计（点到平面EKF迭代）、建图、更新、发布、滑窗
*/

#include "voxel_map.h"

/**
 * @brief 计算某个 LiDAR 点在 body 系下的测量协方差 cov
 *
 * 思路（直观解释）：
 * LiDAR 测量可分解为：
 * 1) range（距离）噪声：沿观测射线方向
 * 2) direction（方向/角度）噪声：垂直于射线方向的两个自由度
 *
 * 将 range/direction 的噪声通过雅可比传播到 3D 坐标空间，得到 3x3 cov。
 *
 * 注意：pb[2]==0 时会做一个很小的修正，避免后续除0。
 */
void calcBodyCov(Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &cov)
{
  if (pb[2] == 0) pb[2] = 0.0001;

  // 点到原点距离（range）
  float range = sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2]);

  // 距离噪声方差（标量）
  float range_var = range_inc * range_inc;

  // 方向噪声：用两个角度自由度近似（这里用 sin(角度误差) 近似小角噪声）
  Eigen::Matrix2d direction_var;
  direction_var << pow(sin(DEG2RAD(degree_inc)), 2), 0,
                   0, pow(sin(DEG2RAD(degree_inc)), 2);

  // 单位方向向量
  Eigen::Vector3d direction(pb);
  direction.normalize();

  // direction_hat 相当于 [direction]x（叉乘矩阵）形式，但符号排列与常规定义一致
  Eigen::Matrix3d direction_hat;
  direction_hat << 0, -direction(2), direction(1),
                   direction(2), 0, -direction(0),
                  -direction(1), direction(0), 0;

  // 构造与 direction 正交的一组基 base_vector1/base_vector2，作为“角度扰动”的切空间基
  Eigen::Vector3d base_vector1(1, 1, -(direction(0) + direction(1)) / direction(2));
  base_vector1.normalize();
  Eigen::Vector3d base_vector2 = base_vector1.cross(direction);
  base_vector2.normalize();

  // N: 3x2，两个正交基向量组成
  Eigen::Matrix<double, 3, 2> N;
  N << base_vector1(0), base_vector2(0),
       base_vector1(1), base_vector2(1),
       base_vector1(2), base_vector2(2);

  // A: range * [direction]x * N
  // 将两个角度扰动映射到 3D 坐标扰动
  Eigen::Matrix<double, 3, 2> A = range * direction_hat * N;

  // cov = range方向方差 + 角度方向方差传播
  cov = direction * range_var * direction.transpose() + A * direction_var * A.transpose();
}

/**
 * @brief 从ROS参数服务器加载 VoxelMapConfig
 * 参数命名与你工程的yaml一致
 */
void loadVoxelConfig(ros::NodeHandle &nh, VoxelMapConfig &voxel_config)
{
  nh.param<bool>("publish/pub_plane_en", voxel_config.is_pub_plane_map_, false);
  
  nh.param<int>("lio/max_layer", voxel_config.max_layer_, 1);
  nh.param<double>("lio/voxel_size", voxel_config.max_voxel_size_, 0.5);
  nh.param<double>("lio/min_eigen_value", voxel_config.planner_threshold_, 0.01);
  nh.param<double>("lio/sigma_num", voxel_config.sigma_num_, 3);
  nh.param<double>("lio/beam_err", voxel_config.beam_err_, 0.02);
  nh.param<double>("lio/dept_err", voxel_config.dept_err_, 0.05);
  nh.param<vector<int>>("lio/layer_init_num", voxel_config.layer_init_num_, vector<int>{5,5,5,5,5});
  nh.param<int>("lio/max_points_num", voxel_config.max_points_num_, 50);
  nh.param<int>("lio/max_iterations", voxel_config.max_iterations_, 5);

  nh.param<bool>("local_map/map_sliding_en", voxel_config.map_sliding_en, false);
  nh.param<int>("local_map/half_map_size", voxel_config.half_map_size, 100);
  nh.param<double>("local_map/sliding_thresh", voxel_config.sliding_thresh, 8);
}

/**
 * @brief 在一个Octree节点内，使用 points 拟合平面并估计 plane_var_
 *
 * 拟合步骤：
 * 1) 计算中心 center_ 和点云协方差 covariance_
 * 2) 特征分解 covariance_，最小特征值对应方向为平面法向 normal_
 * 3) 若最小特征值 < planer_threshold_，认为点集呈平面结构
 * 4) 进一步根据每个点的协方差 points[i].var，通过雅可比传播累计 plane_var_
 *
 * plane_var_ 的用途：
 * - 用于计算残差方差 sigma_l：考虑平面拟合不确定性 + 点测量不确定性
 * - 进而得到 R_inv（加权最小二乘/卡尔曼更新）
 */
void VoxelOctoTree::init_plane(const std::vector<pointWithVar> &points, VoxelPlane *plane)
{
  // 初始化平面属性
  plane->plane_var_ = Eigen::Matrix<double, 6, 6>::Zero();
  plane->covariance_ = Eigen::Matrix3d::Zero();
  plane->center_ = Eigen::Vector3d::Zero();
  plane->normal_ = Eigen::Vector3d::Zero();
  plane->points_size_ = points.size();
  plane->radius_ = 0;

  // 计算二阶矩和一阶矩
  for (auto pv : points)
  {
    plane->covariance_ += pv.point_w * pv.point_w.transpose();
    plane->center_ += pv.point_w;
  }

  // 均值
  plane->center_ = plane->center_ / plane->points_size_;

  // 协方差 = E[xx^T] - mu*mu^T
  plane->covariance_ = plane->covariance_ / plane->points_size_ - plane->center_ * plane->center_.transpose();

  // 特征分解
  Eigen::EigenSolver<Eigen::Matrix3d> es(plane->covariance_);
  Eigen::Matrix3cd evecs = es.eigenvectors();
  Eigen::Vector3cd evals = es.eigenvalues();
  Eigen::Vector3d evalsReal = evals.real();

  // 找到最小/最大特征值索引
  Eigen::Matrix3f::Index evalsMin, evalsMax;
  evalsReal.rowwise().sum().minCoeff(&evalsMin);
  evalsReal.rowwise().sum().maxCoeff(&evalsMax);
  int evalsMid = 3 - evalsMin - evalsMax;

  // 三个特征向量
  Eigen::Vector3d evecMin = evecs.real().col(evalsMin); // 法向
  Eigen::Vector3d evecMid = evecs.real().col(evalsMid);
  Eigen::Vector3d evecMax = evecs.real().col(evalsMax);

  // J_Q：中心点均值对点的雅可比（简单均值模型）
  Eigen::Matrix3d J_Q;
  J_Q << 1.0 / plane->points_size_, 0, 0,
         0, 1.0 / plane->points_size_, 0,
         0, 0, 1.0 / plane->points_size_;

  // 平面判定：最小特征值足够小 -> 点集近似分布在一个平面上
  if (evalsReal(evalsMin) < planer_threshold_)
  {
    // 估计 plane_var_：对每个点协方差进行传播并累加
    for (int i = 0; i < points.size(); i++)
    {
      Eigen::Matrix<double, 6, 3> J; // 平面参数(法向3+中心3) 对 点坐标(3) 的雅可比
      Eigen::Matrix3d F;

      // 这里的推导来自：特征向量对协方差的扰动敏感性
      // 对每个 m != evalsMin，构造 F_m，用于 d(normal)/d(point)
      for (int m = 0; m < 3; m++)
      {
        if (m != (int)evalsMin)
        {
          Eigen::Matrix<double, 1, 3> F_m =
              (points[i].point_w - plane->center_).transpose() /
              ((plane->points_size_) * (evalsReal[evalsMin] - evalsReal[m])) *
              (evecs.real().col(m) * evecs.real().col(evalsMin).transpose() +
               evecs.real().col(evalsMin) * evecs.real().col(m).transpose());
          F.row(m) = F_m;
        }
        else
        {
          Eigen::Matrix<double, 1, 3> F_m;
          F_m << 0, 0, 0;
          F.row(m) = F_m;
        }
      }

      // J 的上半部分：法向对点的雅可比；下半部分：中心对点的雅可比
      J.block<3, 3>(0, 0) = evecs.real() * F;
      J.block<3, 3>(3, 0) = J_Q;

      // 平面参数协方差累加
      plane->plane_var_ += J * points[i].var * J.transpose();
    }

    // 记录平面方向（用于后续残差/可视化）
    plane->normal_   << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
    plane->y_normal_ << evecs.real()(0, evalsMid), evecs.real()(1, evalsMid), evecs.real()(2, evalsMid);
    plane->x_normal_ << evecs.real()(0, evalsMax), evecs.real()(1, evalsMax), evecs.real()(2, evalsMax);

    // 特征值信息
    plane->min_eigen_value_ = evalsReal(evalsMin);
    plane->mid_eigen_value_ = evalsReal(evalsMid);
    plane->max_eigen_value_ = evalsReal(evalsMax);

    // 半径：用最大特征值估计平面在最大方向上的扩展程度
    plane->radius_ = sqrt(evalsReal(evalsMax));

    // 平面参数 d：n^T x + d = 0
    plane->d_ = -(plane->normal_(0) * plane->center_(0) +
                  plane->normal_(1) * plane->center_(1) +
                  plane->normal_(2) * plane->center_(2));

    plane->is_plane_ = true;
    plane->is_update_ = true;

    // 第一次初始化时分配 id（发布marker用）
    if (!plane->is_init_)
    {
      plane->id_ = voxel_plane_id;
      voxel_plane_id++;
      plane->is_init_ = true;
    }
  }
  else
  {
    // 非平面：标记更新但不可作为平面约束
    plane->is_update_ = true;
    plane->is_plane_ = false;
  }
}

/**
 * @brief 初始化当前 Octree 节点：
 * - 点数超过阈值后，尝试拟合平面
 * - 若平面成立 -> 本节点停止细分(octo_state_=0)
 * - 若不成立 -> 开始细分到子节点(octo_state_=1)，并递归处理
 */
void VoxelOctoTree::init_octo_tree()
{
  if (temp_points_.size() > points_size_threshold_)
  {
    init_plane(temp_points_, plane_ptr_);

    if (plane_ptr_->is_plane_ == true)
    {
      // 本节点已经能表示为平面，不再细分
      octo_state_ = 0;

      // 点太多则停止更新，释放缓存点，避免该体素无限涨内存
      if (temp_points_.size() > max_points_num_)
      {
        update_enable_ = false;
        std::vector<pointWithVar>().swap(temp_points_);
        new_points_ = 0;
      }
    }
    else
    {
      // 不是平面：需要细分
      octo_state_ = 1;
      cut_octo_tree();
    }

    init_octo_ = true;
    new_points_ = 0;
  }
}

/**
 * @brief 将当前节点的点分配到8个子节点，并对子节点尝试拟合/继续细分
 * leafnum 编码：
 * xyz[0],xyz[1],xyz[2] 分别表示点是否在中心的正半轴侧
 * leafnum = 4*x + 2*y + z ∈ [0..7]
 */
void VoxelOctoTree::cut_octo_tree()
{
  // 达到最大层则停止
  if (layer_ >= max_layer_)
  {
    octo_state_ = 0;
    return;
  }

  // 1) 把当前节点的点分配到8个子节点
  for (size_t i = 0; i < temp_points_.size(); i++)
  {
    int xyz[3] = {0, 0, 0};
    if (temp_points_[i].point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
    if (temp_points_[i].point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
    if (temp_points_[i].point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

    // 若子节点不存在则创建
    if (leaves_[leafnum] == nullptr)
    {
      leaves_[leafnum] = new VoxelOctoTree(
          max_layer_, layer_ + 1,
          layer_init_num_[layer_ + 1],
          max_points_num_, planer_threshold_);

      leaves_[leafnum]->layer_init_num_ = layer_init_num_;

      // 子节点中心：在父中心基础上按 xyz 偏移 quater_length_
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_   = quater_length_ / 2;
    }

    leaves_[leafnum]->temp_points_.push_back(temp_points_[i]);
    leaves_[leafnum]->new_points_++;
  }

  // 2) 对每个子节点：若点够多，尝试拟合；若仍不平面则继续递归细分
  for (uint i = 0; i < 8; i++)
  {
    if (leaves_[i] != nullptr)
    {
      if (leaves_[i]->temp_points_.size() > leaves_[i]->points_size_threshold_)
      {
        init_plane(leaves_[i]->temp_points_, leaves_[i]->plane_ptr_);

        if (leaves_[i]->plane_ptr_->is_plane_)
        {
          leaves_[i]->octo_state_ = 0;

          // 控内存：点太多就不再更新，并释放缓存点
          if (leaves_[i]->temp_points_.size() > leaves_[i]->max_points_num_)
          {
            leaves_[i]->update_enable_ = false;
            std::vector<pointWithVar>().swap(leaves_[i]->temp_points_);
            new_points_ = 0;
          }
        }
        else
        {
          leaves_[i]->octo_state_ = 1;
          leaves_[i]->cut_octo_tree();
        }

        leaves_[i]->init_octo_  = true;
        leaves_[i]->new_points_ = 0;
      }
    }
  }
}

/**
 * @brief 增量更新Octree（用于地图更新阶段）
 *
 * 情况分支：
 * 1) 还没初始化过：直接缓存点，点数够后 init_octo_tree()
 * 2) 已初始化 & 当前节点是平面：
 *    - 若 update_enable_：每新增 update_size_threshold_ 个点重新拟合一次平面
 *    - 点数达到 max_points_num_ 后停止更新并清空缓存点
 * 3) 已初始化 & 不是平面：
 *    - 若还没到最大层：下钻到对应子节点更新
 *    - 若到最大层：退化为“在当前节点拟合/更新”（即使不是平面也会尝试）
 */
void VoxelOctoTree::UpdateOctoTree(const pointWithVar &pv)
{
  if (!init_octo_)
  {
    new_points_++;
    temp_points_.push_back(pv);
    if (temp_points_.size() > points_size_threshold_) { init_octo_tree(); }
  }
  else
  {
    // 已初始化
    if (plane_ptr_->is_plane_)
    {
      // 当前节点是平面：只需更新平面参数
      if (update_enable_)
      {
        new_points_++;
        temp_points_.push_back(pv);

        // 每累积一定新点重新拟合一次，避免每点更新太贵
        if (new_points_ > update_size_threshold_)
        {
          init_plane(temp_points_, plane_ptr_);
          new_points_ = 0;
        }

        // 点数到上限 -> 停止更新并释放内存
        if (temp_points_.size() >= max_points_num_)
        {
          update_enable_ = false;
          std::vector<pointWithVar>().swap(temp_points_);
          new_points_ = 0;
        }
      }
    }
    else
    {
      // 当前节点不是平面：尝试继续下钻
      if (layer_ < max_layer_)
      {
        int xyz[3] = {0, 0, 0};
        if (pv.point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
        if (pv.point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
        if (pv.point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
        int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

        if (leaves_[leafnum] != nullptr)
        {
          leaves_[leafnum]->UpdateOctoTree(pv);
        }
        else
        {
          // 创建子节点再更新
          leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
          leaves_[leafnum]->layer_init_num_ = layer_init_num_;
          leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
          leaves_[leafnum]->quater_length_   = quater_length_ / 2;
          leaves_[leafnum]->UpdateOctoTree(pv);
        }
      }
      else
      {
        // 到了最大层：无法再细分，退化为在本层更新（即使它不是平面也会周期性尝试拟合）
        if (update_enable_)
        {
          new_points_++;
          temp_points_.push_back(pv);
          if (new_points_ > update_size_threshold_)
          {
            init_plane(temp_points_, plane_ptr_);
            new_points_ = 0;
          }
          if (temp_points_.size() > max_points_num_)
          {
            update_enable_ = false;
            std::vector<pointWithVar>().swap(temp_points_);
            new_points_ = 0;
          }
        }
      }
    }
  }
}

/**
 * @brief 在 Octree 中为世界点 pw 找到“最匹配”的叶节点（平面节点或最大层节点）
 *
 * 递归规则：
 * - 若未初始化/当前就是平面/到最大层：返回当前节点
 * - 否则选择一个子节点继续向下；如果子节点不存在则返回当前节点（表示该位置还不够细）
 */
VoxelOctoTree *VoxelOctoTree::find_correspond(Eigen::Vector3d pw)
{
  if (!init_octo_ || plane_ptr_->is_plane_ || (layer_ >= max_layer_)) return this;

  int xyz[3] = {0, 0, 0};
  xyz[0] = pw[0] > voxel_center_[0] ? 1 : 0;
  xyz[1] = pw[1] > voxel_center_[1] ? 1 : 0;
  xyz[2] = pw[2] > voxel_center_[2] ? 1 : 0;
  int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

  return (leaves_[leafnum] != nullptr) ? leaves_[leafnum]->find_correspond(pw) : this;
}

/**
 * @brief Insert：更“纯粹”的插入（不立即触发更新/拟合），返回插入到的节点
 * 这里的逻辑与 UpdateOctoTree 类似，但它只 push 点，不做 init_plane 或 Update 的触发
 *
 * 适用场景：构建阶段（先收集再统一 init_octo_tree）
 */
VoxelOctoTree *VoxelOctoTree::Insert(const pointWithVar &pv)
{
  // 若未初始化 或 当前就是平面 或 已到最大层：直接放入当前节点
  if ((!init_octo_) || (init_octo_ && plane_ptr_->is_plane_) ||
      (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ >= max_layer_)))
  {
    new_points_++;
    temp_points_.push_back(pv);
    return this;
  }

  // 否则下钻到子节点
  if (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ < max_layer_))
  {
    int xyz[3] = {0, 0, 0};
    xyz[0] = pv.point_w[0] > voxel_center_[0] ? 1 : 0;
    xyz[1] = pv.point_w[1] > voxel_center_[1] ? 1 : 0;
    xyz[2] = pv.point_w[2] > voxel_center_[2] ? 1 : 0;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

    if (leaves_[leafnum] != nullptr) { return leaves_[leafnum]->Insert(pv); }
    else
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_   = quater_length_ / 2;
      return leaves_[leafnum]->Insert(pv);
    }
  }
  return nullptr;
}

/**
 * @brief LIO 核心：迭代状态估计（点到平面约束）
 *
 * 总体流程（每次调用处理一帧下采样点）：
 * 0) 为每个点计算 body 协方差、叉乘矩阵（与 extR/extT 有关）
 * 1) 迭代 max_iterations 次：
 *    a) 用当前 state_ 将 body 点变换到 world（TransformLidar）
 *    b) 将点协方差从 body 传播到 world，得到 pv_list_[i].var
 *    c) 在 voxel_map_ 中对每个点构建点到平面残差 ptpl_list_（OMP）
 *    d) 构建 H, R_inv, meas_vec（残差） -> 迭代EKF更新 state_
 *    e) 收敛判断：旋转增量<0.01deg 且 平移增量<1.5cm (代码用 0.015*? 单位)
 *    f) 触发 rematch 与最终协方差更新
 *
 * 注意：
 * - 这里的数学形式是“信息滤波/迭代KF”风格：使用 H^T R^-1 H 与 P^-1 做融合
 * - state_propagat 是 IMU 预测状态，state_ 是当前迭代估计状态
 */
void VoxelMapManager::StateEstimation(StatesGroup &state_propagat)
{
  // 为本帧每个点预先准备：
  // 1) cross_mat_list_: [p]x（使用 extR/extT 把点转换到IMU/body统一坐标）
  // 2) body_cov_list_: 点在body下的测量协方差
  cross_mat_list_.clear();
  cross_mat_list_.reserve(feats_down_size_);
  body_cov_list_.clear();
  body_cov_list_.reserve(feats_down_size_);

  for (size_t i = 0; i < feats_down_body_->size(); i++)
  {
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    if (point_this[2] == 0) { point_this[2] = 0.001; }

    // 计算点测量协方差（body系）
    M3D var;
    calcBodyCov(point_this, config_setting_.dept_err_, config_setting_.beam_err_, var);
    body_cov_list_.push_back(var);

    // 将点变换到 ext 坐标（用于构造叉乘矩阵）
    point_this = extR_ * point_this + extT_;

    // [p]x：用于旋转扰动对点位置的影响 Jacobian：d(Rp)/d(theta) = -[Rp]x
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);
    cross_mat_list_.push_back(point_crossmat);
  }

  // pv_list_：本帧每个点的 point_b/point_w/var 等（var 每次迭代会更新）
  vector<pointWithVar>().swap(pv_list_);
  pv_list_.resize(feats_down_size_);

  int rematch_num = 0;

  // G: 用于最终协方差更新 (I-G)P
  MD(DIM_STATE, DIM_STATE) G, H_T_H, I_STATE;
  G.setZero();
  H_T_H.setZero();
  I_STATE.setIdentity();

  bool flg_EKF_converged, EKF_stop_flg = 0;

  // 迭代更新
  for (int iterCount = 0; iterCount < config_setting_.max_iterations_; iterCount++)
  {
    double total_residual = 0.0;

    // 1) 用当前 state_ 把点从 body -> world
    pcl::PointCloud<pcl::PointXYZI>::Ptr world_lidar(new pcl::PointCloud<pcl::PointXYZI>);
    TransformLidar(state_.rot_end, state_.pos_end, feats_down_body_, world_lidar);

    // 取出旋转/平移协方差（状态协方差的子块）
    M3D rot_var = state_.cov.block<3, 3>(0, 0);
    M3D t_var   = state_.cov.block<3, 3>(3, 3);

    // 2) 更新 pv_list：点坐标与 world 协方差
    for (size_t i = 0; i < feats_down_body_->size(); i++)
    {
      pointWithVar &pv = pv_list_[i];

      pv.point_b << feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z;
      pv.point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;

      // 点协方差传播（world系）：
      // cov_world = R * cov_body * R^T + 由姿态不确定性引入的项 + 平移不确定性
      // 这里使用叉乘矩阵进行近似传播
      M3D cov = body_cov_list_[i];
      M3D point_crossmat = cross_mat_list_[i];
      cov = state_.rot_end * cov * state_.rot_end.transpose()
          + (-point_crossmat) * rot_var * (-point_crossmat.transpose())
          + t_var;

      pv.var      = cov;
      pv.body_var = body_cov_list_[i];
    }

    // 3) 建立点到平面残差列表（并行）
    ptpl_list_.clear();
    BuildResidualListOMP(pv_list_, ptpl_list_);

    // 统计平均残差（仅调试用）
    for (int i = 0; i < (int)ptpl_list_.size(); i++)
      total_residual += fabs(ptpl_list_[i].dis_to_plane_);

    effct_feat_num_ = ptpl_list_.size();
    cout << "[ LIO ] Raw feature num: " << feats_undistort_->size()
         << ", downsampled feature num:" << feats_down_size_
         << " effective feature num: " << effct_feat_num_
         << " average residual: " << total_residual / effct_feat_num_ << endl;

    /**
     * 4) 构建 H 与 R_inv
     * 残差：r_i = -(n^T p + d) （代码里 meas_vec = -dis_to_plane）
     * H：对状态(旋转+平移)的雅可比
     * R_inv：残差方差的逆（考虑平面不确定性 + 点不确定性）
     */
    MatrixXd Hsub(effct_feat_num_, 6);
    MatrixXd Hsub_T_R_inv(6, effct_feat_num_);
    VectorXd R_inv(effct_feat_num_);
    VectorXd meas_vec(effct_feat_num_);
    meas_vec.setZero();

    for (int i = 0; i < effct_feat_num_; i++)
    {
      auto &ptpl = ptpl_list_[i];

      // 点在body系（匹配时存的）先通过 ext 变换到IMU/body统一坐标
      V3D point_this(ptpl.point_b_);
      point_this = extR_ * point_this + extT_;

      // [p]x
      M3D point_crossmat;
      point_crossmat << SKEW_SYM_MATRX(point_this);

      // 计算平面残差方差 sigma_l：
      // J_nq * plane_var * J_nq^T  + n^T * cov_point * n
      // 其中 J_nq 这里构造为 [ (p - center)^T , (-n)^T ]
      V3D point_world = state_propagat.rot_end * point_this + state_propagat.pos_end;

      Eigen::Matrix<double, 1, 6> J_nq;
      J_nq.block<1, 3>(0, 0) = point_world - ptpl_list_[i].center_;
      J_nq.block<1, 3>(0, 3) = -ptpl_list_[i].normal_;

      // 点测量协方差（这里选择只用“点体坐标测量误差传播到world”的部分）
      M3D var;
      var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_
          * (state_propagat.rot_end * extR_).transpose();

      double sigma_l = J_nq * ptpl_list_[i].plane_var_ * J_nq.transpose();

      // R_inv：残差方差的逆；0.001是数值稳定项
      R_inv(i) = 1.0 / (0.001 + sigma_l + ptpl_list_[i].normal_.transpose() * var * ptpl_list_[i].normal_);

      // H 的旋转部分：
      // d(n^T (R p + t))/d(theta) = ( [p]x * R^T * n )^T（注意符号约定）
      V3D A(point_crossmat * state_.rot_end.transpose() * ptpl_list_[i].normal_);

      // H = [A^T, n^T]
      Hsub.row(i) << VEC_FROM_ARRAY(A),
                     ptpl_list_[i].normal_[0], ptpl_list_[i].normal_[1], ptpl_list_[i].normal_[2];

      // 预乘 R_inv，加速后面构造 H^T R^-1 H 和 H^T R^-1 z
      Hsub_T_R_inv.col(i) << A[0] * R_inv(i), A[1] * R_inv(i), A[2] * R_inv(i),
                             ptpl_list_[i].normal_[0] * R_inv(i),
                             ptpl_list_[i].normal_[1] * R_inv(i),
                             ptpl_list_[i].normal_[2] * R_inv(i);

      // z = -dis_to_plane
      meas_vec(i) = -ptpl_list_[i].dis_to_plane_;
    }

    // 5) 迭代EKF更新（信息形式）
    EKF_stop_flg = false;
    flg_EKF_converged = false;

    // HTz = H^T R^-1 z
    auto &&HTz = Hsub_T_R_inv * meas_vec;

    // H^T R^-1 H
    H_T_H.block<6, 6>(0, 0) = Hsub_T_R_inv * Hsub;

    // K_1 = (H^T R^-1 H + P^-1)^-1
    // 这里使用 state_.cov 的逆与 H^T R^-1 H 融合
    MD(DIM_STATE, DIM_STATE) &&K_1 =
        (H_T_H.block<DIM_STATE, DIM_STATE>(0, 0)
         + state_.cov.block<DIM_STATE, DIM_STATE>(0, 0).inverse()).inverse();

    // G 用于最终协方差更新
    G.block<DIM_STATE, 6>(0, 0) = K_1.block<DIM_STATE, 6>(0, 0) * H_T_H.block<6, 6>(0, 0);

    // vec = state_propagat - state_：预测与当前估计差
    auto vec = state_propagat - state_;

    // solution：迭代更新量（融合观测与预测）
    VD(DIM_STATE) solution =
        K_1.block<DIM_STATE, 6>(0, 0) * HTz
        + vec.block<DIM_STATE, 1>(0, 0)
        - G.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);

    // 应用更新到 state_
    state_ += solution;

    // 收敛判定：旋转 < 0.01deg 且 平移 < 0.015m(代码里 t_add.norm()*100 < 0.015 相当于 <0.00015m？)
    // 注意：这里阈值单位写法略不直观，建议你核对一下项目原始设定。
    auto rot_add = solution.block<3, 1>(0, 0);
    auto t_add   = solution.block<3, 1>(3, 0);
    if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015))
      flg_EKF_converged = true;

    V3D euler_cur = state_.rot_end.eulerAngles(2, 1, 0);

    /*** Rematch 逻辑：收敛或迭代快结束时允许 rematch_num++（用于触发最终协方差更新条件） ***/
    if (flg_EKF_converged || ((rematch_num == 0) && (iterCount == (config_setting_.max_iterations_ - 2))))
      rematch_num++;

    /**
     * 6) 终止条件与协方差更新
     * 当 rematch_num >=2 或 最后一轮迭代时：
     * P = (I - G) P
     */
    if (!EKF_stop_flg && (rematch_num >= 2 || (iterCount == config_setting_.max_iterations_ - 1)))
    {
      state_.cov.block<DIM_STATE, DIM_STATE>(0, 0) =
          (I_STATE.block<DIM_STATE, DIM_STATE>(0, 0) - G.block<DIM_STATE, DIM_STATE>(0, 0))
          * state_.cov.block<DIM_STATE, DIM_STATE>(0, 0);

      position_last_ = state_.pos_end;
      geoQuat_ = tf::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));

      EKF_stop_flg = true;
    }

    if (EKF_stop_flg) break;
  }
}

/**
 * @brief 将点云从 body 变换到 world
 * p_w = rot * (extR*p + extT) + t
 */
void VoxelMapManager::TransformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t,
                                     const PointCloudXYZI::Ptr &input_cloud,
                                     pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud)
{
  pcl::PointCloud<pcl::PointXYZI>().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());

  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);

    // 外参 + 位姿
    p = (rot * (extR_ * p + extT_) + t);

    pcl::PointXYZI pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

/**
 * @brief 首次建图：把当前帧(feats_down_world_)点插入 voxel_map_，然后对每个root voxel做 init_octo_tree()
 *
 * 核心步骤：
 * 1) 为每个点计算协方差 pv.var（这里考虑了状态协方差 + 测量协方差）
 * 2) 按 voxel_size 离散化点坐标得到 VOXEL_LOCATION key
 * 3) 插入/创建对应 VoxelOctoTree root 节点，并把点放进 temp_points_
 * 4) 遍历所有 root voxel，执行 init_octo_tree() 完成平面拟合/细分
 */
void VoxelMapManager::BuildVoxelMap()
{
  float voxel_size       = config_setting_.max_voxel_size_;
  float planer_threshold = config_setting_.planner_threshold_;
  int max_layer          = config_setting_.max_layer_;
  int max_points_num     = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = config_setting_.layer_init_num_;

  std::vector<pointWithVar> input_points;
  input_points.reserve(feats_down_world_->size());

  // 1) 组装 input_points（含协方差）
  for (size_t i = 0; i < feats_down_world_->size(); i++)
  {
    pointWithVar pv;
    pv.point_w << feats_down_world_->points[i].x, feats_down_world_->points[i].y, feats_down_world_->points[i].z;

    // body点用于测量协方差
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    M3D var;
    calcBodyCov(point_this, config_setting_.dept_err_, config_setting_.beam_err_, var);

    // 用姿态/位置协方差传播到 world（更完整的版本）
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);

    var = (state_.rot_end * extR_) * var * (state_.rot_end * extR_).transpose()
        + (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose()
        + state_.cov.block<3, 3>(3, 3);

    pv.var = var;
    input_points.push_back(pv);
  }

  // 2) 将点插入 root voxel
  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const pointWithVar p_v = input_points[i];

    // 体素坐标离散化：loc_xyz = floor(p/voxel_size)（代码用除法并对负数修正）
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }

    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);

    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
    }
    else
    {
      // 创建新的 root voxel 节点
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      voxel_map_[position] = octo_tree;

      // 根节点 quater_length_ = voxel_size/4（用作子节点中心偏移）
      voxel_map_[position]->quater_length_ = voxel_size / 4;

      // 根节点中心在该体素格子中心： (idx+0.5)*voxel_size
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;

      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
    }
  }

  // 3) 对所有root voxel 初始化：拟合平面或继续细分
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); ++iter)
  {
    iter->second->init_octo_tree();
  }
}

/**
 * @brief 给点一个“伪彩色”（仅用于调试/可视化）
 * 这里用 (x+y+z) mod 3 赋三原色。
 */
V3F VoxelMapManager::RGBFromVoxel(const V3D &input_point)
{
  int64_t loc_xyz[3];
  for (int j = 0; j < 3; j++)
    loc_xyz[j] = floor(input_point[j] / config_setting_.max_voxel_size_);

  VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
  int64_t ind = loc_xyz[0] + loc_xyz[1] + loc_xyz[2];

  uint k((ind + 100000) % 3);
  V3F RGB((k == 0) * 255.0, (k == 1) * 255.0, (k == 2) * 255.0);
  return RGB;
}

/**
 * @brief 增量更新地图：将 input_points 插入对应体素，并调用 UpdateOctoTree 更新平面或细分
 */
void VoxelMapManager::UpdateVoxelMap(const std::vector<pointWithVar> &input_points)
{
  float voxel_size       = config_setting_.max_voxel_size_;
  float planer_threshold = config_setting_.planner_threshold_;
  int max_layer          = config_setting_.max_layer_;
  int max_points_num     = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = config_setting_.layer_init_num_;

  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const pointWithVar p_v = input_points[i];

    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }

    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);

    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      voxel_map_[position]->UpdateOctoTree(p_v);
    }
    else
    {
      // 新体素：创建root节点并插入更新
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
      voxel_map_[position]->quater_length_  = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      voxel_map_[position]->UpdateOctoTree(p_v);
    }
  }
}

/**
 * @brief 并行构建所有点的点到平面约束列表
 *
 * 做法：
 * - 对每个点，先根据 voxel_size 找到其所在root voxel
 * - 若该 voxel 存在，则递归 build_single_residual() 尝试找到平面并验证门限
 * - 若失败，再尝试一个“near_position”相邻体素（用于处理点在体素边界、落错格的情况）
 * - 线程安全：使用 mylock 对 useful_ptpl / all_ptpl_list 写入做保护
 *
 * 性能点：
 * - 这里 lock 的粒度是“每个点一次”，还可以优化为线程局部buffer最后合并（但你这里是安全且简单的写法）
 */
void VoxelMapManager::BuildResidualListOMP(std::vector<pointWithVar> &pv_list, std::vector<PointToPlane> &ptpl_list)
{
  int max_layer = config_setting_.max_layer_;
  double voxel_size = config_setting_.max_voxel_size_;
  double sigma_num = config_setting_.sigma_num_;

  std::mutex mylock;
  ptpl_list.clear();

  std::vector<PointToPlane> all_ptpl_list(pv_list.size());
  std::vector<bool> useful_ptpl(pv_list.size());
  std::vector<size_t> index(pv_list.size());

  for (size_t i = 0; i < index.size(); ++i)
  {
    index[i] = i;
    useful_ptpl[i] = false;
  }

#ifdef MP_EN
  omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
  for (int i = 0; i < (int)index.size(); i++)
  {
    pointWithVar &pv = pv_list[i];

    // 计算该点所在的体素坐标
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = pv.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }

    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);

    if (iter != voxel_map_.end())
    {
      VoxelOctoTree *current_octo = iter->second;

      PointToPlane single_ptpl;
      bool is_sucess = false;
      double prob = 0;

      // 先在当前体素内递归寻找平面
      build_single_residual(pv, current_octo, 0, is_sucess, prob, single_ptpl);

      // 若失败：尝试相邻体素（用于跨边界）
      if (!is_sucess)
      {
        VOXEL_LOCATION near_position = position;

        // 下面这些判断的意图是：如果点更靠近体素边界外侧，则去相邻体素再试
        // 注意：这里用 loc_xyz 与 voxel_center_/quater_length_ 比较存在“单位不一致”的风险：
        // loc_xyz 是离散/缩放后的坐标，而 voxel_center_ 是米。原工程可能依赖某种隐含缩放。
        // 你若后续改动该段，请仔细核对单位一致性。
        if (loc_xyz[0] > (current_octo->voxel_center_[0] + current_octo->quater_length_)) { near_position.x = near_position.x + 1; }
        else if (loc_xyz[0] < (current_octo->voxel_center_[0] - current_octo->quater_length_)) { near_position.x = near_position.x - 1; }

        if (loc_xyz[1] > (current_octo->voxel_center_[1] + current_octo->quater_length_)) { near_position.y = near_position.y + 1; }
        else if (loc_xyz[1] < (current_octo->voxel_center_[1] - current_octo->quater_length_)) { near_position.y = near_position.y - 1; }

        if (loc_xyz[2] > (current_octo->voxel_center_[2] + current_octo->quater_length_)) { near_position.z = near_position.z + 1; }
        else if (loc_xyz[2] < (current_octo->voxel_center_[2] - current_octo->quater_length_)) { near_position.z = near_position.z - 1; }

        auto iter_near = voxel_map_.find(near_position);
        if (iter_near != voxel_map_.end())
          build_single_residual(pv, iter_near->second, 0, is_sucess, prob, single_ptpl);
      }

      // 记录结果
      if (is_sucess)
      {
        std::lock_guard<std::mutex> lk(mylock);
        useful_ptpl[i] = true;
        all_ptpl_list[i] = single_ptpl;
      }
      else
      {
        std::lock_guard<std::mutex> lk(mylock);
        useful_ptpl[i] = false;
      }
    }
  }

  // 合并有效约束
  for (size_t i = 0; i < useful_ptpl.size(); i++)
  {
    if (useful_ptpl[i]) { ptpl_list.push_back(all_ptpl_list[i]); }
  }
}

/**
 * @brief 为单个点 pv 寻找匹配平面并构建 residual
 *
 * 递归策略：
 * - 若 current_octo 是平面节点：
 *   1) 计算点到平面距离 dis_to_plane
 *   2) 计算点到平面中心的“平面内距离”range_dis，用于限制匹配范围（半径门限）
 *   3) 计算残差方差 sigma_l（平面+点不确定性）
 *   4) 若 |dis_to_plane| < sigma_num * sqrt(sigma_l) 则匹配成功
 * - 若不是平面节点：
 *   - 若未到最大层：遍历其所有存在的子节点继续递归
 */
void VoxelMapManager::build_single_residual(pointWithVar &pv, const VoxelOctoTree *current_octo,
                                            const int current_layer, bool &is_sucess,
                                            double &prob, PointToPlane &single_ptpl)
{
  int max_layer = config_setting_.max_layer_;
  double sigma_num = config_setting_.sigma_num_;

  // radius_k：平面半径的倍数，用于限制匹配在局部范围内
  double radius_k = 3;

  Eigen::Vector3d p_w = pv.point_w;

  // 情况1：当前节点是平面
  if (current_octo->plane_ptr_->is_plane_)
  {
    VoxelPlane &plane = *current_octo->plane_ptr_;

    // 点到平面距离 |n^T p + d|
    float dis_to_plane = fabs(plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_);

    // 点到中心距离平方
    float dis_to_center = (plane.center_(0) - p_w(0)) * (plane.center_(0) - p_w(0)) +
                          (plane.center_(1) - p_w(1)) * (plane.center_(1) - p_w(1)) +
                          (plane.center_(2) - p_w(2)) * (plane.center_(2) - p_w(2));

    // 平面内距离：sqrt(||p-center||^2 - dis_to_plane^2)
    float range_dis = sqrt(dis_to_center - dis_to_plane * dis_to_plane);

    // 限制在平面“有效半径”内匹配
    if (range_dis <= radius_k * plane.radius_)
    {
      // sigma_l：残差方差（平面参数不确定性 + 点位置不确定性）
      Eigen::Matrix<double, 1, 6> J_nq;
      J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
      J_nq.block<1, 3>(0, 3) = -plane.normal_;

      double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
      sigma_l += plane.normal_.transpose() * pv.var * plane.normal_;

      // 残差门限：|d| < sigma_num * sqrt(sigma_l)
      if (dis_to_plane < sigma_num * sqrt(sigma_l))
      {
        is_sucess = true;

        // 使用高斯似然作为“匹配概率”，若多次递归匹配到多个平面，取概率最大者
        double this_prob = 1.0 / (sqrt(sigma_l)) * exp(-0.5 * dis_to_plane * dis_to_plane / sigma_l);
        if (this_prob > prob)
        {
          prob = this_prob;

          pv.normal = plane.normal_;

          // 填充 point-to-plane 约束
          single_ptpl.body_cov_ = pv.body_var;
          single_ptpl.point_b_  = pv.point_b;
          single_ptpl.point_w_  = pv.point_w;
          single_ptpl.plane_var_= plane.plane_var_;
          single_ptpl.normal_   = plane.normal_;
          single_ptpl.center_   = plane.center_;
          single_ptpl.d_        = plane.d_;
          single_ptpl.layer_    = current_layer;

          // 保存有符号距离（用于构建 meas_vec = -dis）
          single_ptpl.dis_to_plane_ =
              plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_;
        }
        return;
      }
      else
      {
        // 门限未通过，不算成功
        return;
      }
    }
    else
    {
      // 太远，认为不属于该平面约束范围
      return;
    }
  }
  else
  {
    // 情况2：不是平面节点，递归遍历子节点
    if (current_layer < max_layer)
    {
      for (size_t leafnum = 0; leafnum < 8; leafnum++)
      {
        if (current_octo->leaves_[leafnum] != nullptr)
        {
          VoxelOctoTree *leaf_octo = current_octo->leaves_[leafnum];
          build_single_residual(pv, leaf_octo, current_layer + 1, is_sucess, prob, single_ptpl);
        }
      }
      return;
    }
    else
    {
      // 已到最大层且仍不是平面：无法提供约束
      return;
    }
  }
}

/**
 * @brief 发布平面Marker数组
 *
 * 可视化策略：
 * - 收集所有 is_update_ 的平面（避免每次发布全量）
 * - 用 plane_var_ 的 trace 映射颜色：不确定性越大颜色越偏某一侧（Jet colormap）
 * - 用椭圆柱体表示平面：
 *   scale.x/scale.y/scale.z 与特征值相关（3*sqrt(eigen)）
 */
void VoxelMapManager::pubVoxelMap()
{
  double max_trace = 0.25;
  double pow_num = 0.2;

  ros::Rate loop(500);
  float use_alpha = 0.8;

  visualization_msgs::MarkerArray voxel_plane;
  voxel_plane.markers.reserve(1000000);

  std::vector<VoxelPlane> pub_plane_list;
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); iter++)
  {
    GetUpdatePlane(iter->second, config_setting_.max_layer_, pub_plane_list);
  }

  for (size_t i = 0; i < pub_plane_list.size(); i++)
  {
    // 用 plane_var_ 的前三个对角线（法向部分）估计不确定性大小
    V3D plane_cov = pub_plane_list[i].plane_var_.block<3, 3>(0, 0).diagonal();
    double trace = plane_cov.sum();

    if (trace >= max_trace) { trace = max_trace; }
    trace = trace * (1.0 / max_trace);
    trace = pow(trace, pow_num);

    uint8_t r, g, b;
    mapJet(trace, 0, 1, r, g, b);

    Eigen::Vector3d plane_rgb(r / 256.0, g / 256.0, b / 256.0);

    double alpha = pub_plane_list[i].is_plane_ ? use_alpha : 0;
    pubSinglePlane(voxel_plane, "plane", pub_plane_list[i], alpha, plane_rgb);
  }

  voxel_map_pub_.publish(voxel_plane);
  loop.sleep();
}

/**
 * @brief 递归收集被更新过的平面（plane_ptr_->is_update_==true）
 */
void VoxelMapManager::GetUpdatePlane(const VoxelOctoTree *current_octo, const int pub_max_voxel_layer, std::vector<VoxelPlane> &plane_list)
{
  if (current_octo->layer_ > pub_max_voxel_layer) { return; }

  if (current_octo->plane_ptr_->is_update_) { plane_list.push_back(*current_octo->plane_ptr_); }

  // 只有当节点不是平面时才需要递归子节点（平面节点一般作为叶子）
  if (current_octo->layer_ < current_octo->max_layer_)
  {
    if (!current_octo->plane_ptr_->is_plane_)
    {
      for (size_t i = 0; i < 8; i++)
      {
        if (current_octo->leaves_[i] != nullptr)
          GetUpdatePlane(current_octo->leaves_[i], pub_max_voxel_layer, plane_list);
      }
    }
  }
  return;
}

/**
 * @brief 发布单个平面Marker（CYLINDER）
 *
 * pose：
 * - position = 平面中心
 * - orientation = 由 (x_normal, y_normal, normal) 构成的旋转
 *
 * scale：
 * - x/y/z 分别与特征值开方成比例（可表示平面点云形状的“椭球”尺度）
 */
void VoxelMapManager::pubSinglePlane(visualization_msgs::MarkerArray &plane_pub, const std::string plane_ns,
                                     const VoxelPlane &single_plane, const float alpha, const Eigen::Vector3d rgb)
{
  visualization_msgs::Marker plane;
  plane.header.frame_id = "camera_init";
  plane.header.stamp = ros::Time();
  plane.ns = plane_ns;
  plane.id = single_plane.id_;
  plane.type = visualization_msgs::Marker::CYLINDER;
  plane.action = visualization_msgs::Marker::ADD;

  plane.pose.position.x = single_plane.center_[0];
  plane.pose.position.y = single_plane.center_[1];
  plane.pose.position.z = single_plane.center_[2];

  geometry_msgs::Quaternion q;
  CalcVectQuation(single_plane.x_normal_, single_plane.y_normal_, single_plane.normal_, q);
  plane.pose.orientation = q;

  plane.scale.x = 3 * sqrt(single_plane.max_eigen_value_);
  plane.scale.y = 3 * sqrt(single_plane.mid_eigen_value_);
  plane.scale.z = 2 * sqrt(single_plane.min_eigen_value_);

  plane.color.a = alpha;
  plane.color.r = rgb(0);
  plane.color.g = rgb(1);
  plane.color.b = rgb(2);

  plane.lifetime = ros::Duration();
  plane_pub.markers.push_back(plane);
}

/**
 * @brief 根据三个轴向量构造四元数
 * 输入通常要求 x_vec,y_vec,z_vec 互相正交并构成右手系
 */
void VoxelMapManager::CalcVectQuation(const Eigen::Vector3d &x_vec, const Eigen::Vector3d &y_vec,
                                      const Eigen::Vector3d &z_vec, geometry_msgs::Quaternion &q)
{
  Eigen::Matrix3d rot;
  rot << x_vec(0), x_vec(1), x_vec(2),
         y_vec(0), y_vec(1), y_vec(2),
         z_vec(0), z_vec(1), z_vec(2);

  Eigen::Matrix3d rotation = rot.transpose();
  Eigen::Quaterniond eq(rotation);

  q.w = eq.w();
  q.x = eq.x();
  q.y = eq.y();
  q.z = eq.z();
}

/**
 * @brief Jet colormap 映射函数：把标量 v 映射到 RGB
 */
void VoxelMapManager::mapJet(double v, double vmin, double vmax, uint8_t &r, uint8_t &g, uint8_t &b)
{
  r = 255;
  g = 255;
  b = 255;

  if (v < vmin) { v = vmin; }
  if (v > vmax) { v = vmax; }

  double dr, dg, db;

  if (v < 0.1242)
  {
    db = 0.504 + ((1. - 0.504) / 0.1242) * v;
    dg = dr = 0.;
  }
  else if (v < 0.3747)
  {
    db = 1.;
    dr = 0.;
    dg = (v - 0.1242) * (1. / (0.3747 - 0.1242));
  }
  else if (v < 0.6253)
  {
    db = (0.6253 - v) * (1. / (0.6253 - 0.3747));
    dg = 1.;
    dr = (v - 0.3747) * (1. / (0.6253 - 0.3747));
  }
  else if (v < 0.8758)
  {
    db = 0.;
    dr = 1.;
    dg = (0.8758 - v) * (1. / (0.8758 - 0.6253));
  }
  else
  {
    db = 0.;
    dg = 0.;
    dr = 1. - (v - 0.8758) * ((1. - 0.504) / (1. - 0.8758));
  }

  r = (uint8_t)(255 * dr);
  g = (uint8_t)(255 * dg);
  b = (uint8_t)(255 * db);
}

/**
 * @brief 局部地图滑窗：
 * 当系统位置移动超过 sliding_thresh，就删除当前体素中心附近范围外的 root voxels。
 *
 * 坐标：
 * - 将当前位置 position_last_ 除以 voxel_size 得到体素索引
 * - 保留 [idx-half_map_size, idx+half_map_size] 的体素，删除其它
 */
void VoxelMapManager::mapSliding()
{
  if((position_last_ - last_slide_position).norm() < config_setting_.sliding_thresh)
  {
    std::cout<<RED<<"[DEBUG]: Last sliding length "<<(position_last_ - last_slide_position).norm()<<RESET<<"\n";
    return;
  }

  last_slide_position = position_last_;
  double t_sliding_start = omp_get_wtime();

  float loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = position_last_[j] / config_setting_.max_voxel_size_;
    if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
  }

  // 删除范围外体素（体素索引范围）
  clearMemOutOfMap((int64_t)loc_xyz[0] + config_setting_.half_map_size, (int64_t)loc_xyz[0] - config_setting_.half_map_size,
                   (int64_t)loc_xyz[1] + config_setting_.half_map_size, (int64_t)loc_xyz[1] - config_setting_.half_map_size,
                   (int64_t)loc_xyz[2] + config_setting_.half_map_size, (int64_t)loc_xyz[2] - config_setting_.half_map_size);

  double t_sliding_end = omp_get_wtime();
  std::cout<<RED<<"[DEBUG]: Map sliding using "<<t_sliding_end - t_sliding_start<<" secs"<<RESET<<"\n";
  return;
}

/**
 * @brief 删除范围外 root voxels（并释放对应 Octree 内存）
 * 注意：
 * - 这里是“硬删除”，会释放内存 delete it->second
 * - 遍历 unordered_map 删除元素时需要用 it = erase(it) 的写法（你这里是对的）
 */
void VoxelMapManager::clearMemOutOfMap(const int& x_max,const int& x_min,
                                       const int& y_max,const int& y_min,
                                       const int& z_max,const int& z_min )
{
  int delete_voxel_cout = 0;

  for (auto it = voxel_map_.begin(); it != voxel_map_.end(); )
  {
    const VOXEL_LOCATION& loc = it->first;

    bool should_remove =
        loc.x > x_max || loc.x < x_min ||
        loc.y > y_max || loc.y < y_min ||
        loc.z > z_max || loc.z < z_min;

    if (should_remove)
    {
      delete it->second;                 // 释放整个 Octree
      it = voxel_map_.erase(it);         // 从 map 中删除并返回下一个迭代器
      delete_voxel_cout++;
    }
    else
    {
      ++it;
    }
  }

  std::cout<<RED<<"[DEBUG]: Delete "<<delete_voxel_cout<<" root voxels"<<RESET<<"\n";
}