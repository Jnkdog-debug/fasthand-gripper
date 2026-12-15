# FastHand 夹爪控制 V1

程序面向四颗 HD‑1910‑C001。零位是每个 ID 当前编码器数值在本地的偏移，四轴分别辨识。正角统一表示向夹持中心收拢，左右镜像联动。首版输入是共享的肩角和肘角，反馈是四个实测角度。毫米开口和夹持点位置需要后续实测标定。

## 夹持距离与四轴角度

平行模式用 `.venv/bin/python gripper_width.py --parallel --width 30` 预览 30 mm 指面净距。肩 +θ、肘 −θ，按 Short10 ID63p3 两块夹持面在共同高度上的最小水平距离求解。几何范围约 0–65.996 mm。`quantized_width_mm` 为编码器取整后的预测，实机尺寸仍需测量。

旧命令加 `--reference-width` 可沿用参考点间距和单侧补偿。例如旧参考点 30 mm 对应净距 10.16 mm。网页平行模式使用净距。添加 `--execute` 会驱动实机。平行模式使用 joint_reference.json，行程超界仅警告，未拦截。请先核对 outside_recorded_travel_ids，hardware_targets_ready 只表示有参考且编码器目标可表示。

四轴在完全张开的机械限位标为 0 后，先运行 `.venv/bin/python align_urdf_zero.py`，按提示摆到 URDF 直伸姿态，记录四轴读数，保存到 `joint_reference.json`。计算时读取这个姿态参考，输出中 `angle_deg` 是模型关节角，`servo_angle_deg` 是从机械张开限位算起的舵机角度，`encoder_ticks` 是对应新坐标下的目标计数。硬件重新标零后旧的实机行程记录需重新核对。硬件零点待同步期间 `hardware_zero_pending` 标记会阻止旧坐标目标下发。

```bash
cd ~/projects/hd1910-two-finger-gripper/control
.venv/bin/python gripper_width.py --serve
```

打开 `http://127.0.0.1:8767`。输入指尖间距（mm），页面显示 URDF 骨架姿态和四轴角度、编码器目标。终端输出 JSON 可运行 `.venv/bin/python gripper_width.py --width 40`。使用 `--elbow-ratio 0.5` 可将肘角设为肩角的一半。

非平行模式：运动学读取本项目的 URDF 关节位置、轴向与指尖固定变换。每侧肩肘按固定比例内收，默认等角，使用第一段闭合分支。距离定义为两个指尖坐标点的 X 向间距。若实物接触点向中心偏移，页面或 `--contact-offset-mm` 可设置单侧 X 向补偿。实物软件零姿态需与 URDF 零姿态对齐，接触面距离需用实际夹持间距核对。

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

## 内倾试验与装配基准记录

命令行用 `.venv/bin/python gripper_width.py --tilt 10 --width 10` 预览，单侧内倾增量单位为度，范围 0–25。净距按指面共同高度上的最小水平间距计算。肘角等于内倾增量减肩角。显式指定 `--tilt` 时缺少行程或目标越界会拒绝执行。此检查不覆盖运动路径和整机碰撞。网页默认改为内倾指尖夹持（10 mm / 10°），平行模式需在页面选择。

2026-12-13 空载试动使用 `--tilt 10 --width 10 --speed 5 --torque 200 --execute`。按 ID 1、2、3、4 顺序，目标为 634、1554、1582、972（旧零点坐标），到位反馈为 636、1553、1581、974。未测接触力。10 mm 平行目标超出 ID 3、4 记录范围，10° 内倾目标四轴均在记录范围内。

2026-12-15 四轴在直伸姿态用 0x0B 校准指令把当前位置设为 2048，写入 EEPROM 后重新上锁；`joint_reference.json` 的 `urdf_zero_ticks` 全部改为 2048，行程端点整体平移（ID1 1540–2048、ID2 784–2529、ID3 756–2448、ID4 1719–2048）。旧坐标 634/1554/1582/972 对应新坐标 1872/2338/2338/1872。旧参考文件备份在 `joint_reference.before-2048.json`。行程端点是平移值，尚未重新实测。

Short10 CAD 基准待核对。short_finger_layout.py 的 DX / ORIGINAL_AXIS_SPACING 对应约 1.1165°，short_finger.py 两侧采用相同轴向。10 mm 平行模型夹持中心约偏右 1.49 mm，指面末端 Z 相差约 1.48 mm。保留原 CAD、URDF 和实机零位，待测量后区分装配与标定偏差。

## 关节阻抗外环原型

`.venv/bin/python impedance.py --log impedance_shadow.json` 只读采样并计算补偿。仅匹配当前 10 mm 净距、10° 内倾、四轴已使能且静止的网页参数姿态（44 号值 0、速度 1000、转矩上限 1000）。程序不会主动切换姿态。串口由单个进程独占。

空载固定、确认运动范围无人且现场可断电后，`--execute` 允许写入补偿，默认持续 5 秒，`--seconds` 可取 1–15 秒。不要用手对抗通电夹爪。记录每行依次为相对秒数、实测计数、外环计算目标。只读时计算目标不会发送。

每 40 ms 按轴对原目标减反馈的误差去掉 2 计数死区，乘 0.30，再减去 0.008 秒乘低通滤波后的速度。限制每帧变化 1 计数，总偏置 ±4 计数。系数属于位置指令补偿，未经力矩或力传感器标定。未测量受载刚度或稳定裕度。

正常结束回读原目标，保留使能。写过补偿后遇到故障、超时或中断会尝试四轴卸力，未写过则不改变原保持。进程被强杀、串口断开时无法保证卸力，最后指令可能继续保持。禁止用于悬吊物体。

## 海绵主动夹紧试验

`grip.py` 单独运行，不改变原有位置控制。仅用于有独立支撑的软海绵台架试验，结束时卸力。默认只预览，示例按 15 mm 未压缩厚度、单侧内倾 10° 计算。

```bash
.venv/bin/python grip.py --prepare --width 15 --tilt 10
.venv/bin/python grip.py --grasp --width 15 --tilt 10 --strength 0.5
```

加 `--execute` 才控制硬件。先在空载、固定、运动范围清空时执行 prepare，预备间距为厚度加 4 mm。卸力并切断动力电源后放置独立支撑的海绵，清空运动范围再上电执行 grasp。仅接受接近预备位的起点，重新上电后若位置偏移超限会拒绝运行。不要手持试件或悬吊物体。急停或失联时应能直接切断动力电源。

控制器要求两肩同时出现负载和向内跟踪误差。以两肩较大的负载幅值调节位置，strength 在 0–1 之间线性映射为原始值 65–125，0 仍有夹持作用。该映射根据已有海绵记录设置，未经测力标定。每次最多改变约 0.125 mm，接触后附加闭合最多 1.5 mm，指令净距下限为厚度减 5 mm 与 10 mm 的较大值。保持时间从检测接触开始，默认 3 秒，不代表已达到目标负载。正常结束退回预备目标再卸力，异常尝试直接卸力。转矩上限临时设为 200‰。日志 grip-*.json 保留每帧位置、电流、负载、指令与阶段。故障退出或卸力后仍需确认实际状态。

0° 平行与 10° 对比可用同一块 26 mm 海绵预览。15 mm 海绵的平行路径超出右肘记录行程，改用 5° 与 10° 对比。各组均须从匹配的预备姿态开始。

夹紧试验可分设 `--move-torque 200 --hold-torque 250`（单位 ‰）。默认均为 200。仅双侧接触确认后切至保持上限，正常退回前恢复运动上限，每次切换核对回读。转矩上限与相对负载目标独立，改变上限不会直接指定输出力。边界接触要求连续 3 次滤波判定，两肩负载均 ≥40、合计 ≥90、相差 ≤12、内收跟踪偏差均 ≥4 个计数。单侧持续受阻仍会停止。

增量复测参数：`--compression-mm 2 --move-torque 200 --hold-torque 300`。默认值仍为 1.5 mm、200‰、200‰。附加行程以标准路径每毫米 8 段向下取整，受剩余路径限制。foam_supported_300.json 复测从海绵原位固定两肘目标、每个肩轴计数重复三帧，实际指令闭合量须按日志路径反算。此参数组合不代表夹持力提高了固定比例。
