# FR3 + FastHand（无相机及支架）

用于 ROS 2 运动学和可视化。把本目录放入工作空间 src，执行 colcon build --packages-select fr3_fasthand_no_camera_description，加载 install/setup.bash 后运行

```sh
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat "$(ros2 pkg prefix --share fr3_fasthand_no_camera_description)/urdf/fr3_fasthand_no_camera.urdf")"
```

另开终端运行 ros2 run joint_state_publisher_gui joint_state_publisher_gui。RViz 添加 RobotModel，固定坐标 fr3_link0。建议预览姿态为 FR3 关节 1 至 7 依次 0、−45、0、−135、0、90、45 度，手指四轴为零。全零姿态超出第 4、6 轴范围。

本地 franka_description 的 fr3.urdf.xacro 禁用默认手爪后展开，保留原始网格及标准限位。非标准 position_based_velocity_limits 扩展以注释保留，不参与计算。机械臂部分遵循附带 LICENSE 和 NOTICE。新增固定关节从 fr3_link8 到 fr3_gripper_mount，平移为零，绕 Z 转 +90°，按快手定位孔 −Y 对齐法兰 +X。实装后核对定位。名义 gripper_tcp 沿法兰 +Z 119 mm。保留掌上的支架安装孔。

快手肩轴 −110° 至 +45°，肘轴 ±100°。仅供单轴预览，未验证整机全行程碰撞。不要用此文件替代实机控制配置。
