# FAST-LIVO2 数据流说明（新手向）

本文约定：**所有路径均为相对工程根目录**（即包含 `src/`、`include/`、`CMakeLists.txt` 的那一层文件夹）。

---

## 一、先建立整体印象

### 1. 程序从哪里启动？

1. 可执行文件由 `src/main.cpp` 编译进节点（CMake 里名为 `fastlivo_mapping`）。
2. `src/main.cpp` 创建 `LIVMapper` 对象（类定义在 `include/LIVMapper.h`，实现在 `src/LIVMapper.cpp`），注册订阅与发布，然后调用 `run()` 进入主循环。

### 2. 传感器数据从哪进工程？

订阅与发布在 `src/LIVMapper.cpp` 的 `LIVMapper::initializeSubscribersAndPublishers` 里完成，例如：

- 激光：话题名由 `config/*.yaml` 里 `common/lid_topic` 等配置；非 Livox 时走 `sensor_msgs/PointCloud2`，对应回调 `LIVMapper::standard_pcl_cbk`；Livox 走自定义消息，对应 `LIVMapper::livox_pcl_cbk`。
- IMU：`sensor_msgs/Imu`，回调 `LIVMapper::imu_cbk`。
- 图像：`sensor_msgs/Image`，回调 `LIVMapper::img_cbk`。

具体话题字符串以你使用的 `config/avia.yaml`、`config/NTU_VIRAL.yaml` 等为准，由 `launch/*.launch` 加载。

### 3. 为什么要分「回调」和「主循环」两件事？

可以把它想成**前台排队**和**后台取号处理**：

- **回调**（ROS 收到一包消息就触发）：负责把数据**放进队列**，尽量轻量；雷达数据会先经过预处理再入队。
- **主循环** `LIVMapper::run()`（在 `src/LIVMapper.cpp`）：不停地问「雷达、IMU、图像的时间能不能对齐成一帧？」对齐成功才做**状态估计和建图**，并发布结果。

下面按数据实际经过的文件和函数展开。

---

## 二、路径 A：异步入队（回调里发生了什么）

这条线**只负责往缓冲区塞数据**，不直接算位姿。

### 步骤表


| 步骤  | 输入是什么      | 在哪个文件的哪个函数                                                                       | 做了什么                                                                       | 数据最后在哪                                                                         |
| --- | ---------- | -------------------------------------------------------------------------------- | -------------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| A1  | ROS 激光消息   | `src/LIVMapper.cpp` → `LIVMapper::standard_pcl_cbk` 或 `LIVMapper::livox_pcl_cbk` | 加锁，取消息时间戳                                                                  | 准备交给预处理                                                                        |
| A2  | 上一步收到的原始消息 | `src/preprocess.cpp` → `Preprocess::process`（声明在 `include/preprocess.h`）         | 转成工程统一的点云类型 `PointCloudXYZI`，可做盲区、线序、下采样等                                  | 得到一帧点云指针                                                                       |
| A3  | 预处理后的点云    | `src/LIVMapper.cpp` 点云回调末尾                                                       | `lid_raw_data_buffer.push_back(点云)`，`lid_header_time_buffer.push_back(时间)` | 成员队列：`lid_raw_data_buffer`、`lid_header_time_buffer`（定义在 `include/LIVMapper.h`） |
| A4  | ROS IMU 消息 | `src/LIVMapper.cpp` → `LIVMapper::imu_cbk`                                       | 校验时间等条件后 `imu_buffer` 入队                                                   | 成员队列 `imu_buffer`                                                              |
| A5  | ROS 图像消息   | `src/LIVMapper.cpp` → `LIVMapper::img_cbk`                                       | 图像与时间入队                                                                    | 成员队列 `img_buffer`、`img_time_buffer`                                            |


**小结：** 雷达：**话题 → `src/LIVMapper.cpp` 回调 → `src/preprocess.cpp` → 回到回调入雷达队列**。IMU/图像：**话题 → `src/LIVMapper.cpp` 回调 → 直接入各自队列**，不经过 `src/preprocess.cpp`。

```mermaid
flowchart TB
  subgraph S1[ROS 话题输入]
    L[激光 PointCloud2 或 Livox CustomMsg]
    M[IMU sensor_msgs Imu]
    C[图像 sensor_msgs Image]
  end

  subgraph CB[src/LIVMapper.cpp 内回调]
    LC[standard_pcl_cbk 或 livox_pcl_cbk]
    IC[imu_cbk]
    GC[img_cbk]
  end

  subgraph PR[src/preprocess.cpp]
    PP[Preprocess::process]
  end

  subgraph Q[LIVMapper 内队列 见 include/LIVMapper.h]
    B1[lid_raw_data_buffer 与 lid_header_time_buffer]
    B2[imu_buffer]
    B3[img_buffer 与 img_time_buffer]
  end

  L --> LC --> PP --> B1
  M --> IC --> B2
  C --> GC --> B3
```



---

## 三、路径 B：主循环里的一轮（对齐 → IMU → 视觉或激光）

主循环在 `src/LIVMapper.cpp` 的 `LIVMapper::run()`：`while (ros::ok())` 里反复执行下面逻辑。

### 用一句话说清顺序

**取回调塞进队列的数据 → 按时间对齐成一「包」测量 → 用 IMU 把点云理顺（去畸变等）→ 再根据当前模式做视觉更新或激光建图 → 发布话题。**

### 分步表（每步对应文件）


| 步骤  | 函数（均在 `src/LIVMapper.cpp` 的 `LIVMapper` 内，除非另写） | 还涉及哪些文件                                                                             | 在做什么（新手理解）                                                                                                        |
| --- | ----------------------------------------------- | ----------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| B1  | `run()` 里调用 `ros::spinOnce()`                   | ROS 库                                                                               | 处理挂起的回调，让路径 A 的队列有新数据                                                                                             |
| B2  | `sync_packages(LidarMeasures)`                  | 使用 `include/common_lib.h` 里的 `LidarMeasureGroup` 等类型                                | 从 `lid_raw_data_buffer`、`imu_buffer`、`img_buffer` 里按规则**抠出一组时间对齐的数据**放进 `LidarMeasures`；凑不齐就返回 false，本轮什么都不算，继续循环 |
| B3  | `handleFirstFrame()`                            | 无其它 .cpp                                                                            | 第一帧雷达到来时记下起始时间 `_first_lidar_time` 等                                                                              |
| B4  | `processImu()`                                  | 调用 `src/IMU_Processing.cpp` 里 `ImuProcess::Process2`（类在 `include/IMU_Processing.h`） | 用 IMU 与当前这包 `LidarMeasures` 更新滤波器状态，并生成**去畸变**后的点云 `feats_undistort`；同时把状态拷贝给 `state_propagat`、体素模块等              |
| B5  | `stateEstimationAndMapping()`                   | 分支见下表                                                                               | 根据 `LidarMeasures.lio_vio_flg` 决定走视觉还是走激光                                                                         |


**B5 分支（二选一，不是同时跑两边）：**


| 标志含义（枚举在 `include/common_lib.h` 的 `EKF_STATE`） | 调用的函数         | 主要实现文件                                                                                   | 新手可理解成                                  |
| ---------------------------------------------- | ------------- | ---------------------------------------------------------------------------------------- | --------------------------------------- |
| `VIO`                                          | `handleVIO()` | `src/vio.cpp`（`VIOManager`，声明 `include/vio.h`），辅以 `src/frame.cpp`、`src/visual_point.cpp` | 用**相机图像**和地图上的点，做直接法视觉更新，再发布彩色点云、图像等    |
| `LIO` 或 `LO`                                   | `handleLIO()` | `src/voxel_map.cpp`（`VoxelMapManager` 等，声明 `include/voxel_map.h`）                        | 用**激光点**和体素地图做点面匹配、更新地图和位姿，发布里程计、路径、点云等 |


**发布函数**（里程计、路径、点云等）大多仍在 `src/LIVMapper.cpp` 里，以 `publish_odometry`、`publish_path`、`publish_frame_world` 这类名字出现。

**程序退出时：** `run()` 里 `while` 结束后会调用 `savePCD()`（仍在 `src/LIVMapper.cpp`），若配置开启，可把点云存到工程下 `Log/PCD/` 等路径（具体见 yaml 与代码分支）。

```mermaid
flowchart TB
  subgraph LOOP[src/LIVMapper.cpp run 主循环]
    SP[ros spinOnce]
    SY[sync_packages]
    HF[handleFirstFrame]
    PI[processImu]
    SE[stateEstimationAndMapping]
  end

  subgraph Q[src/LIVMapper.h 中成员队列]
    QB1[(lid_raw_data_buffer)]
    QB2[(imu_buffer)]
    QB3[(img_buffer)]
  end

  subgraph IMU[src/IMU_Processing.cpp]
    P2[ImuProcess::Process2]
  end

  subgraph BR[二选一 由 lio_vio_flg 决定]
    VIO[handleVIO 主要 src/vio.cpp]
    LIO[handleLIO 主要 src/voxel_map.cpp]
  end

  subgraph OUT[src/LIVMapper.cpp 内 publish 系列]
    PUB[发布里程计 路径 点云等]
  end

  QB1 --> SY
  QB2 --> SY
  QB3 --> SY

  SP --> SY --> HF --> PI --> SE
  PI --> P2
  SE --> VIO
  SE --> LIO
  VIO --> PUB
  LIO --> PUB
```



---

## 四、时序图（与第三节 B1～B5 同一条调用链）

下面这张时序图描述的是：**某一次** `run()` 循环里，当 `sync_packages` 返回 true 时，函数之间谁先调用谁。与第三节表格一一对应，没有再用「同上」省略。

```mermaid
sequenceDiagram
  participant ROS as ROS 网络与驱动
  participant Run as src/LIVMapper.cpp run
  participant Sync as sync_packages
  participant Pim as processImu
  participant IP as src/IMU_Processing.cpp Process2
  participant Sem as stateEstimationAndMapping
  participant Vio as handleVIO
  participant Lio as handleLIO

  Note over ROS: 回调写入队列 见第二节路径 A
  Run->>Sync: 尝试从队列凑齐一帧测量
  alt sync_packages 返回 false
    Sync-->>Run: 数据未齐 本轮结束
  else sync_packages 返回 true
    Sync-->>Run: LidarMeasures 已填满
    Run->>Run: handleFirstFrame
    Run->>Pim: processImu
    Pim->>IP: Process2
    IP-->>Pim: feats_undistort 与状态更新
    Run->>Sem: stateEstimationAndMapping
    alt 当前为 VIO 更新
      Sem->>Vio: handleVIO 内 processFrame 等
    else 当前为 LIO 或 LO
      Sem->>Lio: handleLIO 内 StateEstimation UpdateVoxelMap 等
    end
  end
```



---

## 五、类型与参数在哪个文件？


| 内容                                                      | 相对路径                                                                                                               |
| ------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------ |
| 状态向量、模式枚举 `SLAM_MODE`、`LidarMeasureGroup`、`StatesGroup` | `include/common_lib.h`                                                                                             |
| 点云与 Eigen 别名、`Pose6D`                                   | `include/utils/types.h`                                                                                            |
| 雷达预处理类 `Preprocess`                                     | `include/preprocess.h`，实现 `src/preprocess.cpp`                                                                     |
| IMU 与去畸变 `ImuProcess`                                   | `include/IMU_Processing.h`，实现 `src/IMU_Processing.cpp`                                                             |
| 体素地图与 LIO                                               | `include/voxel_map.h`，实现 `src/voxel_map.cpp`                                                                       |
| 视觉前端 `VIOManager`、帧与地图点                                 | `include/vio.h`、`include/frame.h`、`include/visual_point.h`；实现 `src/vio.cpp`、`src/frame.cpp`、`src/visual_point.cpp` |
| 传感器话题名、噪声、外参、是否启用图像雷达                                   | `config/` 下各数据集 yaml，由 `launch/` 下对应 `.launch` 加载                                                                  |


相机内参通常来自 `config/camera_*.yaml`，通过 `src/LIVMapper.cpp` 里 `initializeComponents` 中的 `vk::camera_loader::loadFromRosNs("laserMapping", ...)` 读入（与节点命名空间一致）。

---

## 六、可选：高频 IMU 位姿传播（与主循环并行）

当配置项 `uav/imu_rate_odom` 映射到成员 `imu_prop_enable` 为 true 时（在 `src/LIVMapper.cpp` 的 `readParameters` 从 ROS 参数服务器读取），`initializeSubscribersAndPublishers` 里创建的定时器会周期性调用 `imu_prop_callback`（仍在 `src/LIVMapper.cpp`）。

作用：在 LIO 或 EKF 更新之后，用 IMU 继续向前积分，发布话题 `/LIVO2/imu_propagate`。  
**不改变** `sync_packages` 的判据，只是多一条并行输出，便于飞控等高频消费位姿。

---

## 七、新手阅读代码的推荐顺序

1. `src/main.cpp`：入口。
2. `include/LIVMapper.h`：成员变量（队列名、发布器、`p_pre`、`p_imu`、`vio_manager`、`voxelmap_manager`）。
3. `src/LIVMapper.cpp`：`initializeSubscribersAndPublishers`、`standard_pcl_cbk` / `livox_pcl_cbk`、`imu_cbk`、`img_cbk`、`run`、`sync_packages`、`processImu`、`handleVIO`、`handleLIO`。
4. `src/preprocess.cpp`：雷达如何变成 `PointCloudXYZI`。
5. `src/IMU_Processing.cpp`：`Process2` 与去畸变。
6. `src/voxel_map.cpp` 与 `src/vio.cpp`：两条估计分支的细节。

按此顺序跟一遍，就和第二、三节的「路径 A / 路径 B」对上了。