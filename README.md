# FastHand · 双指四舵机夹爪

FastHand 用四颗 HD-1910-C001 分别驱动左右两指的肩关节和肘关节。通过调节两节手指的相对角度，夹爪可以平行夹持，也可以让指尖向内倾斜，捏住小物体。

## FR3 末端装配

| 实机安装 | CAD 装配图 |
| :---: | :---: |
| <img src="docs/images/fr3-mounted.png" alt="FR3 腕部安装的双指夹爪和相机" width="378"> | <img src="docs/images/fr3-cad.png" alt="从掌部下方观察四颗舵机与腕部支架的布局" width="347"> |

掌部连接 FR3 腕座，左右肩轴相距 86 mm。每侧近端指节连接肩轴与肘轴，远端 U 形叉架带动指尖转动。可下载 [掌部与相机座模型](FreeCAD/FastHand_FR3_Palm_Gemini305_ID63p3.FCStd)、[Short10 近端叉架](FreeCAD/Proximal_Yoke_18_Short10.FCStd) 和 [打印件](STL/ID63p3_Short10/)。

## 台架夹持演示

| 双指展开 | 指尖内倾夹持方块 |
| :---: | :---: |
| <img src="docs/images/bench-open.png" alt="台架上展开的双指、掌部和舵机走线" width="480"> | <img src="docs/images/bench-pinch.png" alt="左右指尖从两侧捏住白色方块" width="300"> |

平行夹持时，肘角与肩角大小相等、方向相反。捏取时，肘角等于单侧内倾角减去肩角。内倾让指尖先接触物体，实际夹持力还取决于接触位置和关节输出力矩。

用浏览器打开 [离线姿态与力臂分析页](control/pinch.html) 可调节开口和内倾角。实机操作见 [控制与标定说明](control/README.md)。当前样机直伸时四轴读数均为 2048，行程端点由旧坐标平移得到，仍需实测复核。

## 阻抗控制与后续计划

[阻抗原型](control/impedance.py) 在 10 mm 开口、单侧内倾 10° 的固定姿态下，每 40 ms 根据关节位置误差和估计速度计算弹簧与阻尼补偿。每次最多调整 1 个编码器计数，总偏移限制在 ±4 个计数。默认只记录计算结果。该原型尚未标定指尖刚度或夹持力。

下一步计划用测力计标定不同开口下的电流与指尖力，再验证受力退让、卸载回位和接触丢失时的响应。训练数据中应分别记录目标位置、实测位置和电流，避免把原始负载读数当作牛顿值。

## V0.2 原型设计与出图

输入文件和两张参考图在 vendor/ 和 references/。原始 STEP 文件名为 HD-1910，内部总装名称为 HL-2915-C002。舵机规格及孔型以实物或厂商图纸为准。

- 结构：每指两个主动关节，四个舵机均用主动盘和同轴随动盘。远端关节按 CAD 红线改为独立 U 形叉架。前后耳板直接贴盘，横梁位于远端舵机轴前方 16–20 mm，指尖固定在横梁端面。
- 接口：前、后舵盘端面在参考舵机坐标 Z=6.5 和 -22.5 mm，间距 29 mm。两耳各有一组等分四孔（节圆直径 12 mm）及中心螺钉让位。指尖与横梁用两个安装位，横梁通孔 Ø2.6 mm、指尖预留 Ø2.1 mm 底孔。紧固件规格、螺纹、加工公差、接线和承载后续实物确认。装配时先将两盘及中心紧固件按舵机要求定位，指尖紧固螺钉从 U 的开口侧安装。
- 参数：肩轴距 86 mm，近端轴距 57 mm，远端轴至指尖端 48 mm，软垫厚 3 mm。FreeCAD 打开参数表可改四个尺寸和四个关节角。STEP 保存零位。CAD 面板可用 wide、nominal、pinch 三个姿态及 grip_cycle 测试动作。
- 出图：运行 `cad run src/gripper.py`，然后用 `cad model export <id> <path.step>` 导出。FreeCAD 原生模型用 FreeCAD Python 运行 `src/build_freecad.py <path.FCStd>` 重建。
- 验证：七个抽样姿态未发现新增零件间或新增零件与舵机之间可测的体积重叠。四个外壳端面与支架为共面贴装，布尔内核未能计算这四对，夹爪使用的舵机 STEP 本身另有螺钉等内部重叠。结果只覆盖已抽样的姿态。装配样机和夹持力还需测试。

## 代码仓库

控制、标定、平行夹持和满速下发在 `control/`，URDF 在 `URDF/fasthand_fr3_description/`，生成脚本在 `src/`。

本仓库不包含 `STEP/`、`vendor/` 和 URDF 网格大文件。URDF 网格单独放在 [fasthand-fr3-description](https://github.com/Jnkdog-debug/fasthand-fr3-description)。
