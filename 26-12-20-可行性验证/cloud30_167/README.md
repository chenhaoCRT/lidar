# 实机双帧 167 组
两段文件夹时间 163335 和 163628。第 60 对之后编码器报告多走一步，停机回退补拍。实拍首尾约 +29.66°、−51.49°，以用户中途停止为终点。照片留在开发板。顺序见 pairs.csv。
运行 python reconstruct.py 可从 profiles_v2.npz 重建，依赖 numpy 和 opencv-python。metric.py 另需 Pillow 和 Windows 微软雅黑。scan_18mm.ply 单位毫米，near_2m.ply 按每帧光轴距离裁剪。以电机标称 0.5° 排列，用 18 mm 镜头、110 mm 基线、光心前偏 36 mm、IMU 零位 −4°、95 cm 单点标定估算。未验证绝对精度。
ortho_raw_mm.png 为正视图原始投影深度，16 位毫米，0 无效。ortho.png 为局部插值显示，2 mm/像素，红近蓝远。comparison.png 为等比例正视与俯视图。depth_mm.png 为按步号排列的相机光轴深度。
