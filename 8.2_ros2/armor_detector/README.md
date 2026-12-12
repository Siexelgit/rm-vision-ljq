一  项目简介
装甲板检测系统
armor_detector：订阅相机图像，检测装甲板，发布检测结果+四角点坐标
camera_publisher（改了写死jazzy）：驱动相机
二者通过/image_raw 话题通信。

二  环境与构建
cd ~/ros2_ws
colcon build --packages-select camera_publisher armor_detector
source install/setup.bash

三  运行指令
实机：
source ~/ros2_ws/install/setup.bash
ros2 launch armor_detector detect.launch.py          #起相机+检测
ros2 run image_view image_view --ros-args -r image:=/armor_detector/result_image   #新开终端 看图

离线：
ros2 run armor_detector image_publisher_test.py --ros-args -p image_path:=$HOME/ros2_ws/src/armor_detector/test.jpg -p fps:=5.0   #终端1
ros2 run armor_detector armor_detector_node                                                                            #终端2
ros2 run image_view image_view --ros-args -r image:=/armor_detector/result_image                                       #终端3

四  检测消息定义
Armor.msg：uint8 RED=1、uint8 BLUE=2、uint8 color、float32[8] kpts。kpts = x0,y0,x1,y1,x2,y2,x3,y3，顺序 左上→右上→右下→左下。
Armors.msg：std_msgs/Header header + Armor[] armors。
约定：本帧无目标也发布，armors: []

五  订阅/发布话题与 QoS

/image_raw
  方向：订阅；类型：sensor_msgs/Image
  订阅端：keep_last(1) + reliable + volatile（只处理最新帧，防止积帧导致移出画面后残留旧框）
  发布端（相机）：keep_last(10) + reliable

/armor_detector/result_image
  方向：发布；类型：sensor_msgs/Image；keep_last(1) + reliable

/armor_detector/armors
  方向：发布；类型：armor_detector/msg/Armors；keep_last(1) + reliable

六  算法简介
颜色分割 → 灯条拟合→ 几何配对 → ROI 纹理校验 → 部件独占去重

七  性能测试

测试条件：Ubuntu 24.04 + ROS 2 Jazzy，检测节点单线程运行。

已测
  输入   约 200 Hz
  输出 约 200 Hz，
  单帧处理耗时  小于 5 ms

未采集
  相机帧率      ros2 topic hz /image_raw
  端到端延迟    ros2 topic delay /armor_detector/armors


