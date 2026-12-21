# 激光线提取 V2 · 0.5° 实机数据

使用 Python 3、numpy、opencv-python。进入本目录后，直接从随包的候选峰重建：

    python select_peaks.py
    python reconstruct.py
    python test_v2.py

在板端 ~/lidar/captures/fast05_20261220_160700/v2 重新读取上一级目录中的 pairs.csv 与 418 张照片时，先运行 python extract_v2.py .. . 再执行上述三条。原始图片留在板上。extract_legacy.py 仅供参考。metric.py 用于在原 Windows 环境生成正视和俯视图，额外依赖 Pillow 和微软雅黑。

全幅正差分，BGR 权重 0.55、0.32、0.13。分列估计噪声并搜索三个局部峰；原绿色亮芯分支作为第四个候选。亚像素定位后，按邻列与前后两帧支持度和强度排序，每个扫描格保留一个主峰。其他候选可能是光晕，未直接合入点云。实机采集逻辑未更改。

对照旧版 190313 点，本版 215472 点。覆盖率按 209×1164 计算，并非准确率。末段边缘弱信号、反光、多次反射及物体遮挡仍可能导致误检和缺口。未用真实距离验证精度。
18 mm 焦距、110 mm 基线、36 mm 转轴前偏移，95 cm 单点模型。depth_mm.png 为逐行光轴深度毫米，ortho_raw_mm.png 为无插值等比例正投影，0 表示缺失。ortho.png 为局部插值显示，1 mm/像素，红近蓝远；黑底不代表测到 0 mm。scan_18mm.ply 单位毫米。
