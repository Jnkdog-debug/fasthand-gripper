# FastHand FR3 双指夹爪 URDF

本包来自 `FastHand_FR3_Gemini305_Short10_ID63p3_Fit.step`，包含 Ø63.30 mm 掌根、两侧缩短 10 mm 的近端指节，以及垂直安装的 Gemini 305。用 ROS 2 打开时请保留整个包目录，URDF 的网格通过 `package://fasthand_fr3_description/` 解析。

## 坐标和关节

- 根坐标为 `fr3_gripper_mount`，原点在 FR3 安装贴合面中心，+Z 指向指尖，+X 从左肩指向右肩。与机械臂模型连接时，由实际法兰方向和定位特征确定固定关节的绕 Z 转角。
- `left_shoulder_joint`、`left_elbow_joint`、`right_shoulder_joint`、`right_elbow_joint` 独立运动。URDF 以 STEP 姿态为零，四个关节的正角均使该侧向内收。初始建模区间为 −10° 到 +14°。CAD 中两侧肩轴至肘轴均为 47.5 mm。
- `left_fingertip` 和 `right_fingertip` 随手指运动。`gripper_tcp` 是沿根坐标 +Z 方向 119 mm 的固定名义点。
- `gemini305_optical_frame` 采用 ROS 光学坐标，+Z 指向画面前方、+X 向右、+Y 向下。安装后的光学 +Z 与掌根 +Z 同向。原点是从 CAD 前窗估算的基线中点，手眼标定后可替换为实际传感器坐标。

## 使用

把 `fasthand_fr3_description` 放入 ROS 2 工作空间的 `src`，然后运行：

```sh
colcon build --packages-select fasthand_fr3_description
source install/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p robot_description:="$(cat "$(ros2 pkg prefix --share fasthand_fr3_description)/urdf/fasthand_fr3.urdf")"
```

另开终端运行 `joint_state_publisher_gui` 来发布关节状态。RViz 中用 `fr3_gripper_mount` 作为固定坐标，并添加 RobotModel。

URDF 的长度、质量、角度分别用 m、kg、rad。STL 是毫米，URDF 中按 0.001 缩放。碰撞网格保留结构件、舵机外壳和相机外壳，转轴附近的内部零件仅参与显示和质量估算。惯性按 CAD 计算，打印件用均匀等效密度 1.25 g/cm³，舵机每个按 21 g、相机按 68 g 分配，估算总质量为 0.325 kg。关节的速度、力矩和行程按模型初值填写，连接实机前需要按舵机安装零位、控制方向及实测行程校准。 [ROS 坐标约定 REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst#suffix-frames) · [Gemini 305 规格](https://www.orbbec.com/gemini-305/) · [HD-1910-C001 规格书索引](https://wiki.xgorobot.com/kb/common-resources/res_zh_servo_hd1910)
