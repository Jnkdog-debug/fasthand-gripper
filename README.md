# 双指四舵机夹爪 V0.2

输入文件和两张参考图在 vendor/ 和 references/。原始 STEP 文件名为 HD-1910，内部总装名称为 HL-2915-C002。舵机规格及孔型以实物或厂商图纸为准。

- 结构：每指两个主动关节，四个舵机均用主动盘和同轴随动盘。远端关节按 CAD 红线改为独立 U 形叉架。前后耳板直接贴盘，横梁位于远端舵机轴前方 16–20 mm，指尖固定在横梁端面。
- 接口：前、后舵盘端面在参考舵机坐标 Z=6.5 和 -22.5 mm，间距 29 mm。两耳各有一组等分四孔（节圆直径 12 mm）及中心螺钉让位。指尖与横梁用两个安装位，横梁通孔 Ø2.6 mm、指尖预留 Ø2.1 mm 底孔。紧固件规格、螺纹、加工公差、接线和承载后续实物确认。装配时先将两盘及中心紧固件按舵机要求定位，指尖紧固螺钉从 U 的开口侧安装。
- 参数：肩轴距 86 mm，近端轴距 57 mm，远端轴至指尖端 48 mm，软垫厚 3 mm。FreeCAD 打开参数表可改四个尺寸和四个关节角。STEP 保存零位。CAD 面板可用 wide、nominal、pinch 三个姿态及 grip_cycle 测试动作。
- 出图：运行 `cad run src/gripper.py`，然后用 `cad model export <id> <path.step>` 导出。FreeCAD 原生模型用 FreeCAD Python 运行 `src/build_freecad.py <path.FCStd>` 重建。
- 验证：七个抽样姿态未发现新增零件间或新增零件与舵机之间可测的体积重叠。四个外壳端面与支架为共面贴装，布尔内核未能计算这四对，夹爪使用的舵机 STEP 本身另有螺钉等内部重叠。结果只覆盖已抽样的姿态。装配样机和夹持力还需测试。

## 代码仓库

控制、标定、平行夹持和满速下发在 `control/`，URDF 在 `URDF/fasthand_fr3_description/`，生成脚本在 `src/`。

本仓库不包含 `STEP/`、`vendor/` 和 URDF 网格大文件。URDF 网格单独放在 [fasthand-fr3-description](https://github.com/Jnkdog-debug/fasthand-fr3-description)。
