# 激光深度重建 1.0 离线版

在本目录运行，依赖 Python 3.8+、numpy 和 opencv-python。无需连接设备。

```sh
python scan.py wall measured
python scan.py synthetic simulated
python scan.py csv replay --manifest frames.csv
```

- wall 从 95 cm 标定照片提取一条激光线，彩色预览纵向重复 64 次便于查看。这是标定回代，不能用于评价真实精度。
- synthetic 生成模拟场景的激光线坐标，验证深度计算和点云投影，未模拟相机噪声。
- csv 输入表头为 pitch_deg,file。每行填写原始 IMU Pitch 和相对 CSV 所在目录的图片路径。示例 frames.csv 仅有一帧，替换为实拍序列即可。图片需为 1164×880、同视野、同拉伸的蓝色激光预览，当前算法寻找下半幅白色亮芯及蓝色边缘。
- 限位 1 到 2 向内取整为 +26.4° 到 −88.3°，0.1° 一行。按最近角度匹配，缺行不插值。该网格只用于离线计算。
- depth_mm.png 为 16 位扫描深度图，每行一个角度，每列对应图像水平像素，0 无效。depth_color.png 近暖远冷，黑色无效，色标范围见 summary.json。profiles.npz 保留角度、线中心和轴向深度，cloud.ply 为毫米点云。
- 单点近似 Z(mm)=950×322.182065/(激光行号−439.5−0.01229896×(列号−581.5))。假设激光平面平行光轴。点云假设焦距 1164 预览像素，可传 --focal 修改。俯仰角为 −4° 减原始 Pitch，忽略镜头畸变与转轴偏心。仅作可行性分析。
