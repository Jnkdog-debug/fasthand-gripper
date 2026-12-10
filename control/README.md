# FastHand 夹爪控制 V1

程序面向四颗 HD‑1910‑C001。零位是每个 ID 当前编码器数值在本地的偏移，四轴分别辨识。正角统一表示向夹持中心收拢，左右镜像联动。首版输入是共享的肩角和肘角，反馈是四个实测角度。毫米开口和夹持点位置需要后续实测标定。

## 夹持距离与四轴角度

平行夹持的几何计算使用 `.venv/bin/python gripper_width.py --parallel --width 40`。该模式以 URDF 零姿态为参照，肩角为 θ、肘角为 −θ，保持末节朝向。40 mm 的几何解约为肩 +28.84°、肘 −28.84°。

平行模式下发只需要 `joint_reference.json` 里的 URDF 零姿态参考。`measure_travel.py` 记录的四轴内限位保留作参考，但不再拦截目标；几何解 0–85.8 mm 都可以下发，机械限位由舵机失速检测保护。下发时用 `gripper_width.py --parallel --width 40 --execute`，或在网页勾选“平行模式”后点“执行到实机”。目标按 `urdf_zero_ticks + 关节角 / 0.0879°` 计算，四轴方向均为内收加计数；肘在平行解中为负角，编码器目标会小于直伸参考。实测指面在平行姿态约 40 mm 处相碰，更小的物体会需要末节内折的捏取姿态。

四轴在完全张开的机械限位标为 0 后，先运行 `.venv/bin/python align_urdf_zero.py`，按提示摆到 URDF 直伸姿态，记录四轴读数，保存到 `joint_reference.json`。计算时读取这个姿态参考，输出中 `angle_deg` 是模型关节角，`servo_angle_deg` 是从机械张开限位算起的舵机角度，`encoder_ticks` 是对应新坐标下的目标计数。硬件重新标零后旧的实机行程记录需重新核对。硬件零点待同步期间 `hardware_zero_pending` 标记会阻止旧坐标目标下发。

```bash
cd ~/projects/hd1910-two-finger-gripper/control
.venv/bin/python gripper_width.py --serve
```

打开 `http://127.0.0.1:8767`。输入指尖间距（mm），页面显示 URDF 骨架姿态和四轴角度、编码器目标。终端输出 JSON 可运行 `.venv/bin/python gripper_width.py --width 40`。使用 `--elbow-ratio 0.5` 可将肘角设为肩角的一半。

运动学读取本项目的 URDF 关节位置、轴向与指尖固定变换。每侧肩肘按固定比例内收，默认等角，使用第一段闭合分支。距离定义为两个指尖坐标点的 X 向间距。若实物接触点向中心偏移，页面或 `--contact-offset-mm` 可设置单侧 X 向补偿。实物软件零姿态需与 URDF 零姿态对齐，接触面距离需用实际夹持间距核对。

求解区间来自四轴已记录行程，端点容差默认为 1°，可通过 `--calibration-tolerance-deg` 调整。URDF 中原先的 −10°～+14° 是建模初值。计算结果提供弧度角、角度和带圈数的编码器坐标。整数计数对应的回算距离见 JSON 的 `quantized_width_mm`。

页面点击“执行到实机”后，以默认 5°/s 从实测当前位置插值运动并读取四轴反馈，到位保持。“停止并卸力”会停止后续目标并关闭输出。程序针对已读到的模式 4 和全角度反馈，保持 EEPROM 锁开启，临时把最小/最大角度设为 0/0 启用多圈目标，转矩限制使用请求值（慢速默认 200，满速默认 1000）。这些运行设置在 RAM 生效。位置目标采用带 BIT15 方向位的符号幅值编码。首次 1.4° 往返联动已做实机反馈验证。

完整夹持路径仍需在实物上核对。实物零姿态、接触面偏移和整机碰撞会影响实际夹持效果。终端直接下发使用 `.venv/bin/python gripper_width.py --width 40 --execute`。速度用 `--speed` 设置（默认 5°/s，上限 1000°/s）。加 `--native-speed` 时按 HLS `WritePosEx` 把加速度、位置、转矩、速度一起写进 41 号块，默认舵机速度 3400、运动转矩 1000；到位或碰到物体后保持该转矩。实测 20% 转矩会明显限速，可用 `--torque` 和 `--servo-speed` 调整。网页可勾选“满速”并填转矩。

## 交互校准

```bash
cd ~/projects/hd1910-two-finger-gripper/control
.venv/bin/python calibration_panel.py
```

浏览器会打开本机面板，也可以访问 `http://127.0.0.1:8766`。预设为左肩 **2**、左指 **1**、右肩 **3**、右指 **4**。选择一轴，按实际姿态点击“当前位置设为零位”。点击“记录方向起点”，向夹持中心转动该轴，再点击“确认内收方向”。最后分别摆到两个实际可用端点，记录 A、B，顺序不限。原始反馈越过 4095 时继续显示和记录。

每次点击保存选中轴。重新记录零位会按已有物理端点重新换算角度，其他轴的校准保留。只有某轴仍报故障、失联或反馈太旧时，需要恢复读数后继续记录。已有校准可以逐项补全。

使用现有舵机调试工具摆姿态时，先在面板点击“暂停读取 / 释放串口”，摆好后关闭调试工具串口并恢复读取。方向起点在暂停期间保留。相邻两次采样之间应转动小于半圈，以便识别单圈反馈跨圈。固件重新上电后，请在已知姿态核对读数。原来的 `.venv/bin/python calibrate.py` 命令现在也会打开面板。终端菜单用 `.venv/bin/python calibrate.py --cli`。

各项校准单独保存在 `calibration.json`。程序通过串口读取舵机，只有这个本地文件会被修改。上面的虚拟环境随本机项目配置，换机器时用下方的命令安装依赖。默认通过 USB 转接板的固定设备路径连接，换转接板时用 `--port` 指定。

## 先采零，再辨识

下列命令在项目的 `control` 目录下运行。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python gripper.py ports
gripper_port=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B61032873-if00
```

本机已经通过该 USB 转接板以 1 Mbps 采集了 ID 1–4 的软件零位，依次为 3692、3500、2823、2384，保存在 `calibration.json`。从下方的关节辨识开始。同一时刻只让一个程序打开串口，USB 转接板重新插入后可用 `ports` 查看设备名。只有需要重设零位时，才在目标零姿态执行下面的 `zero --overwrite`。重采会清除先前的关节映射及行程记录。

```bash
python gripper.py --port "$gripper_port" --baud 1000000 probe --ids 1 2 3 4
python gripper.py --port "$gripper_port" --baud 1000000 zero --ids 1 2 3 4 --overwrite
```

一次辨识一个关节。用现有的舵机调试工具把你正在观察的那一轴向内转动一段可明显观察的角度，其余轴保持刚才的零姿态。关闭调试工具的串口，再运行下方对应命令。程序比较四个 ID 和零位的变化，自动记录有明显变化的 ID 以及编码器的正负方向。下一轴开始前让上一轴回零。循环检查四个关节。

关节 ID 可以先记录在校准文件中，再单独辨识内收方向。状态和读数校准支持带方向的全角度反馈。若手动摆出的实测端点落在当前舵机指令范围外，选项 **4** 会保存这个端点并显示指令范围。运动指令按实测行程和舵机配置共同校验，开始运动前也检查当前位置在单圈范围内。

```bash
python gripper.py --port "$gripper_port" identify left_shoulder
python gripper.py --port "$gripper_port" identify right_shoulder
python gripper.py --port "$gripper_port" identify left_elbow
python gripper.py --port "$gripper_port" identify right_elbow
python gripper.py --port "$gripper_port" status
```

## 对称位置控制

把每关节已实测的外展角和内收角用 `limit 关节名 下限 上限` 记录到校准文件，按从零位量的度数填写。程序同时检查硬件回读的角度范围。URDF 的演示角度和硬件行程各自独立。下方只展示 3° 小动作的命令格式，执行前以自己的实测值为准。

```bash
python gripper.py move --shoulder 3 --elbow 3
python gripper.py --port "$gripper_port" enable --execute-hls
python gripper.py --port "$gripper_port" move --shoulder 3 --elbow 3 --execute-hls
```

- 普通 `move` 只显示计划写入的编码器数值。确认实物型号、固件适用 HLS 寄存器后，实发用 `--execute-hls`。如用非默认波特率，给每个读取或实发命令都加上 `--baud`。
- `enable` 在零附近发送当前位置作为保持目标并回读。有的固件收到目标就会自动使能，四轴仍处于关闭状态时，程序再发使能指令。成功到位后舵机保持位置。程序分步同步发送，遇到故障、失联或跟踪偏差时停止发送后续目标。停止发送后舵机可能继续执行最后一帧并保持。确认夹爪空载且可以释放后，用 `python gripper.py --port "$gripper_port" disable --execute-hls` 卸力。
- 首次联动时空载，机械臂停在固定姿态。单轴实测行程属于各轴单独的范围，联动前要确认肩肘组合不会让两个指尖互顶。程序不向舵机 EEPROM 写入数据。
- 飞特型号页提示不同固件可能用不同内存表。本程序面向单圈 HLS，支持四轴同为模式 0 或模式 4。实际这四颗已读到模式 4，因此本机运动只同步写目标位置 42，速度由主机分步控制，保留舵机原来的模式、增益、限流和转矩设置。一个完整流程还要做实机回读和小幅常规联调。
  
## 接入 FR3

先把四轴 ID、方向、零位和可用联动范围定下来。夹爪这边维持串口位置控制，`status` 里的 `joint_state` 已给出和 URDF 一致的关节名及弧度位置。FR3 机械臂的末端位置由现有 `franka_ros2` / MoveIt 2 对接，以法兰和 `gripper_tcp` 的变换为基准。上层任务依次协调“机械臂到位 → 夹爪到位 → 机械臂继续”，并检查两套反馈。本版提供夹爪侧程序，FR3 动作侧要匹配现场的控制栈、机器人地址和 TCP 标定。

[HD-1910 模式 4 资料索引](https://wiki.xgorobot.com/kb/common-resources/res_zh_servo_hd1910) · [HD-1910 型号接入说明](https://ftservo.github.io/ftservo-wiki/products/models/hd-1910-c001/software/) · [HLS 内存表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-hls/) · [FT-SCS 数据包协议](https://ftservo.github.io/ftservo-wiki/reference/protocol/ft-scs/) · [Franka 开发接口](https://franka.de/develop)
