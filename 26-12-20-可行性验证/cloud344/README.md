# 双帧实机扫描 · 344 对
开发板 ~/lidar/captures 下 pair_20261220_154022 与 pair_20261220_154640 两段。原始照片保留在板端。extract344.py 在板端将开关帧差分，关帧取色。压缩中间数据 paired344.npz 已包含在本包。
本地安装 numpy 和 opencv-python 后执行 python reconstruct.py 即可重建。默认偏移为镜头前方 36 mm。python reconstruct.py 0 0 0 可重算无偏移版，会覆盖默认输出。
scan344.ply 为旋转中心坐标系，单位 mm，X 向右，Y 向上，Z 向前。near_2m.ply 按每帧相机轴向深度截取 2 m 内的点。uncorrected.ply 为补偿前对照。
行角度从首帧 Pitch 19.1272° 起每步减 0.1°。仰角 = −4° − Pitch。先沿相机 Z 加 36 mm，再绕水平轴旋转。angles.csv 保留标称角和实测角。
depth_mm.png 为逐行相机轴向深度，16 位毫米，0 无效。depth.png 为对数显示，红近蓝远，黑色无效。转轴补偿仅改变点云坐标。
95 cm 单点标定，假设焦距 1164 预览像素，未标定畸变和激光平面。远处距离尤其不可靠，仅供可行性观察。
