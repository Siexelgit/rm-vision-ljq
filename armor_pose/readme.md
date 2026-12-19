一 功能
订阅 /armor_detector/armors 与 /armor_detector/result_image，
用标定内参对每块装甲板做平面 PnP，发布相机光学系下的 rvec、tvec
与重投影误差，并输出同帧对照图


二 环境与构建
依赖：ROS 2 Jazzy、OpenCV、cv_bridge、message_filters、armor_interfaces

三 编译&运行
cd ~/ros2_ws
colcon build --packages-select armor_interfaces armor_detector camera_publisher armor_pose
source install/setup.bash
（终端1）相机
ros2 run camera_publisher camera_publisher --ros-args -p pixel_format:=bayer -p exposure_auto:=0 -p exposure_time_us:=80000.0 -p gain_db:=10.0
（终端2）检测
ros2 run armor_detector armor_detector_node
（终端3）位姿
ros2 run armor_pose armor_pose_node --ros-args -p camera_file:=$HOME/ros2_ws/src/armor_pose/camera.yml


四 话题与消息
/armor_pose/poses        armor_interfaces/msg/ArmorPoseArray  reliable keep_last(1)
/armor_pose/debug_image  sensor_msgs/Image                    reliable keep_last(1)
ArmorPose: uint8 color；float64[3] rvec；float64[3] tvec（米）；float32 rms（像素）
无可用解时发布空数组；未收到新帧则不发布。


五 实物尺寸与四点对应
装甲板：两灯条中心距 135mm，灯条长 55mm。
物体系原点取板中心，X 指向右灯条、Y 向下、Z 垂直板面向外。
0 号 左灯条上端  (-67.5, -27.5, 0) mm
1 号 右灯条上端  ( 67.5, -27.5, 0) mm
2 号 右灯条下端  ( 67.5,  27.5, 0) mm
3 号 左灯条下端  (-67.5,  27.5, 0) mm


六 相机标定
标定板：9x6 内角点，方格标称 25mm，打印后实测 23.8mm（按 23.8mm 参与计算）
采集：31 张，覆盖远近、左右倾 25/40°、上下倾 25/40°、画面四角；
      固定曝光 80000us、增益 10dB、Bayer RG8、1440x1080
标定集：28 张，重投影 RMS 0.229 px
留出图：3 张（未参与标定），RMS 0.137 / 0.251 / 0.322 px
         说明该高阶项不可辨识，采用五参数模型
内参：fx=1834.30  fy=1837.12  cx=688.19  cy=542.95
畸变：k1=-0.06969  k2=0.16516  p1=0.00017  p2=-0.00398  k3=0.766
有效性条件：分辨率、像素格式、对焦位置均不得改变，否则需重标


七 实验结果

目标   color  tvec(x, y, z)                      rms(px)
红板   1      (-0.0437, -0.2738, 1.9044)         0.662
蓝板   2      ( 1.3416, -0.8573, 4.5937)         0.011

手算校验（fx≈917, cx≈344, cy≈271.5）：
红板中心像素 (323,139) → X=(323-344)*1.904/917=-0.044，Y=(139-271.5)*1.904/917=-0.275
与 PnP 解一致，说明内参缩放、点序、几何模型均正确。

求解库自测（合成闭环）：15/15 通过，位姿恢复误差 <1e-5；
负例 1（点序错位）：rms 2.5px 但 z=0.815m（真值 2.000m），说明重投影小不等于距离对；
负例 2（尺寸填两倍）：rms 0.000 而 z=4.000m，距离正好翻倍。

实时链路（第三讲指标）：
相机出图 24.1Hz（Bayer RG8，USB2 链路）；检测输出 24.1Hz，与输入 1:1；
端到端延迟 18ms（ros2 topic delay，window 192）；
算法单帧处理 <5ms（离线 200Hz 压测不丢帧）。