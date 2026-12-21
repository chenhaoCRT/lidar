# IMU 归零与补偿

从仓库根目录操作。下面的预检会打开 IMU 和电机串口，读取当前状态，不发送运动指令。需要 Linux 开发板、Python 3 和 pyserial。

```sh
cd ~/lidar
python3 -B -m imu.imu_to_zero
```

也可用 `python3 -B imu/imu_to_zero.py`。旧的根目录路径已移除。**添加 `--zero` 会驱动电机返回水平位置**，不会重新写入 IMU 硬件参考。云台没有机械限位，实机运动前须重新核实零点、起步范围、行程、线缆及断电条件。

| 文件 | 用途 |
|---|---|
| [imu_to_zero.py](imu_to_zero.py) | 回零预检与电机回零，使用硬件归零后的 Pitch 0° |
| [imu_reference.py](imu_reference.py) | 核对参考寄存器，转换当前读数和历史限位坐标 |
| [imu_static_pitch.py](imu_static_pitch.py) | 停稳后计算相对起点的补偿转角，不参与安全限位 |
| [限位 1](motor_limit1.json) · [限位 2](motor_limit2.json) | 早期实测记录，均未启用，不能直接当作当前控制参数 |
| [imu_resume.py](imu_resume.py) · [imu_guarded.py](imu_guarded.py) | 历史联动与续跑试验，使用前查阅[试验条件](../docs/imu_motor_limits.md) |

其余试验脚本和 `imu_to_zero.py.before_offset` 仅供追溯。部分旧脚本在加载时就会访问硬件，请勿批量执行或导入。

[硬件参考与双向验证记录](../26-12-20-可行性验证/26-12-21-IMU标定/README.md) · [返回项目首页](../README.md)
