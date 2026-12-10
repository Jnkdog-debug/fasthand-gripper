# 快手手指双指手掌 V0.1

以 vendor/快手2.STEP 的根部舵机外壳定位。上、下支耳夹住外壳后段，各有两只 Ø2.1 mm 通孔，对应同一组实测轴线，孔距 16 mm。舵机轴距默认 86 mm，FreeCAD 参数表可修改。手掌外形 110 × 33.5 × 36 mm。

中央腕座当前预留 30 × 12 mm 的四孔布局（Ø4.5 mm），中间 Ø10 mm 通孔。腕座是初版接口，需按实际机器人法兰更新。支耳按参考几何名义贴合，装配间隙、锁紧方式和螺钉长度待实物确认。

FastHand_Palm.FCStd 是独立手掌的原生模型。FastHand_Palm.step 是其实体导出。FastHand_Palm_Fit.step 使用两份原始手指几何做静态试装。已重新导入检查轴线和外形，并在当前姿态检查手掌与两指之间的干涉。试装文件没有关节运动约束，未检查全行程或承载。

Text-to-CAD 生成源是 src/palm.py。原生 FreeCAD 生成源是 src/build_palm_freecad.py。
