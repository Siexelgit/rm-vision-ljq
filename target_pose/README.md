# target_pose

目标板识别与相机光学系位姿解算。

## 功能

节点订阅 `/image_raw`，在图像中识别目标板，用 PnP 解算目标板相对相机光学坐标系的位姿，发布 `geometry_msgs/PoseStamped` 到 `/target_pose`。同时发布带标注的调试图 `/target_pose/debug_image`。

## 依赖

- ROS 2 Jazzy
- OpenCV（core / imgproc / calib3d / highgui）
- rclcpp、sensor_msgs、geometry_msgs、cv_bridge

## 编译

```bash
cd ~/ros2_ws
colcon build --packages-select camera_publisher target_pose
source install/setup.bash
```

## 运行

三个终端，每个终端先执行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

终端 1，相机：

```bash
ros2 run camera_publisher camera_publisher --ros-args \
  -p backend:=auto \
  -p pixel_format:=bayer \
  -p exposure_auto:=false \
  -p exposure_time_us:=20000.0 \
  -p gain_db:=15.0 \
  -p publish_scale:=0.5
```

终端 2，位姿解算：

```bash
ros2 run target_pose target_pose_node --ros-args \
  -p camera_file:=$HOME/ros2_ws/src/target_pose/config/camera.yml \
  -p board_size_mm:=150.0
```

终端 3，查看调试图：

```bash
ros2 run rqt_image_view rqt_image_view
```

在下拉框选择 `/target_pose/debug_image`，取消勾选 `Smooth scaling`。

查看位姿：

```bash
ros2 topic echo /target_pose
```

## 话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 订阅 | /image_raw | sensor_msgs/Image |
| 发布 | /target_pose | geometry_msgs/PoseStamped |
| 发布 | /target_pose/debug_image | sensor_msgs/Image |

位姿的 `frame_id` 为 `camera_optical_frame`，遵循光学坐标系约定：X 向右、Y 向下、Z 向前（沿光轴指向被测物）。

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| camera_file | camera.yml | 相机内参文件 |
| board_size_mm | 200.0 | 目标板黑框外边长（mm） |
| smooth_alpha | 0.55 | 姿态平滑系数 |
| max_reproj_px | 6.0 | 重投影误差上限，超过则丢弃 |
| lost_reset | 10 | 连续丢失帧数阈值 |
| min_area_ratio | 0.002 | 候选框最小面积占比 |
| max_area_ratio | 0.90 | 候选框最大面积占比 |
| square_tol | 0.35 | 允许的宽高比偏差 |
| inner_ratio_min | 0.45 | 白区与黑框面积比下限 |
| inner_ratio_max | 0.85 | 白区与黑框面积比上限 |
| circle_ratio_min | 0.03 | 中心圆与白区面积比下限 |
| circle_ratio_max | 0.40 | 中心圆与白区面积比上限 |
| min_side_px | 20 | 候选框最小边长（像素） |

## 检测方法

灰度化后先做 Otsu 反相二值化，失败时依次尝试 90/110/130/150/170 五个固定阈值。二值图先做 5×5 椭圆核开运算，断开黑框与暗背景之间的细连接。

在 `RETR_TREE` 层级中查找满足以下条件的候选：

1. 面积占整图 0.002~0.90
2. 最小外接矩形的宽高比偏差 ≤ 0.35
3. 存在子轮廓（白区），且白区与黑框面积比在 0.45~0.85
4. 存在孙轮廓（中心圆），且中心圆与白区面积比在 0.03~0.40

第 3 条的 0.45 下限是关键：目标板黑框较粗，白区占比约 0.58；而贴在板后的灰色硬纸板白区占比只有 0.33，这个阈值用来排除误检到外层纸板的情况。

选定候选后用最小外接矩形筛选，再用 `approxPolyDP` 取真实四边形角点，最后用 `cornerSubPix` 做亚像素精化。检测在 640×512 分辨率上执行。

## 位姿解算

物体坐标系取黑框四个角：

```text
(-L/2, +L/2, 0)
(+L/2, +L/2, 0)
(+L/2, -L/2, 0)
(-L/2, -L/2, 0)
```

其中 L 为 `board_size_mm`，Z 轴垂直板面指向相机。

用 `solvePnPGeneric` 配合 `SOLVEPNP_IPPE` 求出两组解，再以重投影误差为主、结合与上一帧的角度和距离连续性作为代价，选出其中一组。

输出前对四元数做符号连续化：若与上一帧的点积为负则取反，避免在接近 180° 时出现符号翻转导致的姿态跳变。

## 目标板尺寸

`board_size_mm` 不是手工估算，而是从题目提供的 `target.png` 反算：

- PNG 内嵌 300 DPI 元数据
- 图像 2362 px，对应 200.0 mm
- 黑框外沿 1772 px，对应 **150.0 mm**
- 白区 1348 px，对应 114.1 mm
- 中心圆 568 px，对应 48.1 mm

因此取 `board_size_mm = 150.0`。该数值假定打印时按 100% 原尺寸输出。

## 实测结果

相机内参由棋盘格标定得到，标定集 11 张，重投影 RMS 0.148 px，fx = 878.032、fy = 879.068，二者相差 0.12%。

距离对比（卷尺测量，存在人工误差）：

| 卷尺距离 | 解算距离 | 偏差 |
|---|---|---|
| 0.50 m | 0.517 m | +3.4% |
| 0.80 m | 0.745 m | −6.9% |
| 1.30 m | 1.124 m | −13.6% |

前两项在 10% 以内。第三项测量时目标板偏离光轴约 0.47 m，实验条件有限，用尺子大概测量，无法保证精度，该组数据参考价值有限。

姿态稳定性：在约 0.76 m 处将目标板左右偏转约 ±30°，解算距离保持在 0.764 / 0.764 / 0.724 m，姿态四元数连续变化，未出现跳变。

## 性能

相机以 bayer 格式采集、曝光 20 ms，发布前降采样至 640×512，`/image_raw` 实测约 38 Hz，抖动标准差 0.0003。

## 已知限制

- 目标板距离过近（小于约 0.4 m）时，板子白边被画面边缘和暗背景挤压，可能导致漏检。
- 未完成绝对距离的外部校验以外的独立标定验证，距离绝对值依赖目标板尺寸的准确性。
- 内参与相机型号绑定，更换相机后需重新标定。