# 第四讲（下）：位姿转换

## 1. 任务与环境

视觉模块只能在相机坐标系里给出目标位姿，而决策和跟踪需要的是本体坐标系下的位姿。这一讲做了两件事：用 tf2 把整车 TF 树发出来；把坐标变换从视觉模块里拆出去，做成一个独立节点，只通过一个 PoseStamped 话题跟视觉模块通信。

环境：Ubuntu 24.04，ROS 2 Jazzy，tf2 / tf2_ros，OpenCV。

代码在 autoaim_tf 包里，三个可执行文件：gimbal_tf 发云台动态变换，pose_transformer 做位姿换系，launch 里另有一组 static_transform_publisher 发固定外参。

## 2. 坐标系定义

| 坐标系 | 含义 | X | Y | Z |
| --- | --- | --- | --- | --- |
| world | 场地世界系，静止 | 场地前 | 场地左 | 竖直上 |
| base_link | 车体 | 车头 | 车左 | 车顶 |
| gimbal_link | 云台，原点在转轴 | 云台前 | 云台左 | 云台上 |
| camera_link | 相机本体 | 镜头朝向 | 相机左 | 相机上 |
| camera_optical_frame | 相机光学系 | 图像右 | 图像下 | 光轴向前 |
| imu_link | IMU 安装点 | 同 gimbal_link | 同 | 同 |

base_link、gimbal_link、camera_link 用 REP-103 的右手系，camera_optical_frame 按讲义改成光学系（X 右、Y 下、Z 前）。这样改是因为 PnP 解出来的位姿天然在光学系里，视觉模块不用做任何翻转。

固定外参：云台到相机平移 (0.05, 0.0, 0.02) m，姿态一致；相机本体到光学系是 rpy = (-90°, 0, -90°)。imu_link 与 gimbal_link 原点重合，现在只占一个名字，方便以后换 IMU 安装方式。

## 3. 旋转表示与转换

/imu/quaternion 的类型是 autoaim_msgs/Orienta，一共 8 个 float32，前四个是四元数的 w、x、y、z，后四个字段在这份数据里恒为 0。

四元数适合连乘和插值，欧拉角适合人读。调试时一直用 tf2_echo 对照两者：某帧 base_link 到 camera_optical_frame 的四元数是 (-0.364, 0.590, -0.483, 0.535)，对应 RPY (-87.7°, 16.3°, -99.8°)。其中 -87.7° 来自光学系的安装角，剩下的 16.3° 和 -99.8° 是云台当时的姿态。

欧拉角按 ZYX 内旋定义，R = Rz(yaw) · Ry(pitch) · Rx(roll)。C++ 里不出现欧拉角，tf2 内部用四元数存储和插值，这样不会遇到万向锁，也不用手动处理矩阵的正交化和四元数归一化。

## 4. 变换矩阵

齐次变换写成 4x4：

H = [ R  t ]
    [ 0  1 ]

核心公式是讲义里那条：

ᴮT_A(t_C) = ᴮT_G(t_C) · ᴳT_C · ᶜT_A(t_C)

三项对应三件事。ᴮT_G 是云台相对本体的姿态，直接取 IMU 四元数，每来一帧更新一次；ᴳT_C 是云台到相机的固定外参，由 static_transform_publisher 发一次就不变；ᶜT_A 是目标在相机系里的位姿，由 target_pose 节点解 PnP 得到。乘起来就得到目标在本体系下的位姿，而且因为 ᴮT_G 带时间戳，整个结果也是带时间的。

camera_link 到 camera_optical_frame 的旋转按 rpy = (-90°, 0, -90°) 展开：

R = [ 0  0  1
     -1  0  0
      0 -1  0 ]

第三列 (1, 0, 0) 说明光学系 Z 轴（光轴）就是 camera_link 的 +X，相机朝前看；第二列 (0, 0, -1) 说明光学 Y 向下就是相机的 -Z，和"相机上"的定义对得上。这一条在 RViz 里能直接看出来：光学系的蓝轴总是指向云台前方。

## 5. 时间同步

这一节的数据都在离线 bag（26.8 s，1247 帧图像 + 1247 帧 IMU）上测得，用的是 scripts/bag_time_check.py，直接读 sqlite，每条消息只取前 12 字节解析 header，不把图片读进内存。

第一个问题是 IMU 没有时间戳。Orienta 里没有 header，只有 8 个 float32，gimbal_tf 只能用收到消息时的 now() 打戳，等于假设 IMU 的传输延迟可以忽略。

第二个问题是图像时间戳和 bag 落盘时间不是同一个时钟。把 /image_raw 的 header.stamp 解析出来和 messages 表的 timestamp 比较，偏移是常量 1784169282.5 秒：第一帧 header 是 4561.765 s，最后一帧 4588.557 s，首尾偏移只差 14 ms。相机侧用的是以设备启动为基准的时钟，不是 epoch 时间。这意味着直接拿 header.stamp 去查 TF 一定会 extrapolation。

第三个问题是回放时图像会掉。bag 内图像是 46.5 Hz，ros2 topic hz /image_raw 实测只有 4.5 到 6 Hz。单帧约 1.3 MB，reliable 加 KeepLast(1)，DDS 侧跟不上。

第四个问题是两路数据本身是同步的。图像与最近一帧 IMU 的袋内时间差，平均 4.35 ms，中位数 3.69 ms，最大 12.32 ms，约半帧，姿态配准误差的上限就在这个量级。

处理办法是统一时间基准：ros2 bag play 加 --clock，所有节点开 use_sim_time:=true，让 now()、/clock 和 TF 时间戳都落在 bag 时间域。另外 --loop 不能和 --clock 一起用，循环时 /clock 会跳回起点，时间倒退会破坏 tf2 缓存，之后所有查询都失败。

| 量 | 实测值 |
| --- | --- |
| bag 时长 / 消息数 | 26.796 s / 2494（各 1247） |
| 图像袋内间隔 | 均值 21.49 ms，中位数 23.48 ms，最大 49.56 ms |
| IMU 袋内间隔 | 均值 21.50 ms，中位数 23.33 ms，最大 32.16 ms |
| header 与落盘时间偏移 | 常量 1784169282.5 s |
| 图像与最近 IMU 时间差 | 平均 4.35 ms，最大 12.32 ms |
| 回放实测图像率 | 4.5 ~ 6 Hz |
| 动态 TF 发布率 | 23.937 Hz = 46.5 × 0.5 |

## 6. 架构

数据流是单向的：/image_raw 进 target_pose，出 /target_pose（PoseStamped，frame_id 为 camera_optical_frame）；pose_transformer 订阅它，查一次 TF，左乘 ᴮT_C，发到 /target_pose_base（frame_id 为 base_link）。/imu/quaternion 单独进 gimbal_tf，只负责发动态 TF。视觉和变换之间只有一条 PoseStamped，变换模块不知道位姿是检测来的还是别处发的。

| 节点 | 订阅 | 发布 |
| --- | --- | --- |
| gimbal_tf | /imu/quaternion | /tf（base_link → gimbal_link） |
| pose_transformer | /target_pose | /target_pose_base |
| world_to_base 等 4 个 | 无 | /tf_static |
| target_pose | /image_raw | /target_pose |

TF 树的四条静态边：world → base_link、gimbal_link → camera_link、camera_link → camera_optical_frame、gimbal_link → imu_link；一条动态边 base_link → gimbal_link。

## 7. 运行

四个终端，时间基准要一致：

ros2 bag play ~/move_translate_bag --rate 0.5 --clock

ros2 launch autoaim_tf pose_tf.launch.py use_sim_time:=true

ros2 run target_pose target_pose_node --ros-args -p use_sim_time:=true -p camera_file:=/home/siexel-luo/ros2_ws/src/target_pose/config/camera.yml

python3 ~/ros2_ws/src/autoaim_tf/scripts/pose_injector.py --ros-args -p use_sim_time:=true

## 8. 结果

view_frames 抓到的树：

world → base_link → gimbal_link → camera_link → camera_optical_frame
                                → imu_link

gimbal_link 的 rate 是 23.937，buffer_length 5.013，跟 IMU 同频，说明动态 TF 没有额外定时器、也没有丢帧。

作业二用注入位姿验证解耦：在 camera_optical_frame 下发 (0, 0, 2.0)，/target_pose_base 收到 base_link 下的 (1.2134, -1.6508, 0.0726)，模长 2.0500，理论值 √(2.05² + 0.02²) = 2.0501。两条消息的 stamp 完全相同，只有 frame_id 变了，说明变换链 ᴮT_A = ᴮT_G · ᴳT_C · ᶜT_A 没写错，旋转保长性成立。

## 9. 问题与改进

bag 画面里装甲板的两白两蓝灯条清晰可辨，但 target_pose 一直判 no target，因为阈值是按自己相机的那套曝光和距离调的，换数据就要重调。这是检测模块的问题，不属于本讲范围，先记为待办。

时间上的四个问题在第 5 节都列了，改进方向是：图像落盘时按系统时间重打戳，或者标定一次偏移量做统一；IMU 消息加上 header，让姿态有自己的时间；图像降分辨率或压缩后再传，避免 reliable 传输跟不上。
