/**
 * @file main.cpp
 * @brief FAST-LIVO2 可执行入口：ROS 节点名 laserMapping（惯例对应 laser mapping，即激光建图）。
 *
 * 程序流程：初始化 ROS → 创建 LIVMapper（LiDAR / IMU / 相机融合建图主类）→
 * 注册话题订阅与发布 → 进入主循环 run()，完成同步、状态估计与建图。
 * 具体算法与数据流见 LIVMapper、VIOManager、VoxelMapManager、ImuProcess、Preprocess。
 */
#include "LIVMapper.h"

int main(int argc, char **argv)
{
  // 注册节点名 laserMapping（与 launch 一致；ROS 中常见激光建图节点命名）
  ros::init(argc, argv, "laserMapping");
  ros::NodeHandle nh;
  // 用于发布/订阅压缩或原始图像话题
  image_transport::ImageTransport it(nh);
  // 融合建图主类：缓冲传感器数据、调用 LIO/VIO、维护体素地图
  LIVMapper mapper(nh);
  mapper.initializeSubscribersAndPublishers(nh, it);
  // 阻塞运行，内部 spin 并处理同步后的测量
  mapper.run();
  return 0;
}