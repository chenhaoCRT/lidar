# 扫描控制台

## 访问和预览

浏览器访问 https://robot.utell.asia/scan ，使用原站点认证。香橙派主动建立 SSH 反向隧道，服务器仅在回环地址 18763 接收转发，板端 API 监听 127.0.0.1:18762。不要把该 API 暴露在公网，认证由前置 Nginx 负责。拥有站点账号的人也有设备控制权限。

选择历史批次后，网页从同源下载 cloud.ply 或 near.ply 到浏览器内存。默认深度着色按原始 Z 值映射，原色来自关光帧。仅支持本项目导出的二进制小端 PLY，每点为 3 个 float32 毫米坐标和 3 个 uint8 颜色。正交视图以各轴 1% 到 99% 分位数取景，极远点可能在画面外，缩小即可查看。交互时抽样，松手后按全量点绘制。下载文件本身不裁剪。移动设备可勾选平移。

## 现场操作

1. 确认行程无遮挡、光路封闭、供电和现场断电手段可用，保持现场看护。设备没有机械限位。
2. 确认 GPIO84 已初始化为输出高电平、串口空闲、IMU 参考一致、STOP 存在且为空。重启后 GPIO 可能未初始化。先核对接线和实际关光状态，不要删除 STOP 绕过自检。
3. 在空闲时开启预览。默认曝光 50 ms、增益 60、继电器等待 25 ms、差分阈值 14。调整曝光或增益后重新开启预览。扫描时显示关光帧。
4. 上下限在历史坐标 −81° 至 +30° 内，跨度至少 1°。采集步长为 0.1°、0.2° 或 0.5°。先向上定位，再向下采集。定位允许从下限以下进入扫描区，当前角高于上限时请检查起位。标称步长不代表测量精度。
5. 点击开始并二次确认。保持发起页前台在线，心跳约 2.5 秒一次，失联约 12 秒请求停止。网页停止通过 STOP 通知采集程序，现场紧急情况直接断电。不要与手动扫描并行。
6. 停止后选中保存的批次计算。重算更新 web_result，保留原始帧。深度彩色预览上下翻转以符合现场方向，16 位深度原图和角度表仍按采集顺序排列，0 表示缺测。

## 开发与部署

在仓库根执行 `node frontend/build.mjs`，提交模板、pointcloud.js 和生成的 console/index.html。板端页面每次请求从磁盘读取，替换 HTML 后刷新即可。扫描途中不要刷新控制页。纯前端变更不需要重启服务。

板端目录为 ~/lidar，使用 Python 3.9、NumPy、OpenCV、Pillow、pyserial 和 ASI SDK。服务解释器和账号见 deploy/scan。首次部署需由管理员审查脚本并独立准备 SSH 密钥、限制反向监听地址的 authorized_keys、已核对的 known_hosts 和站点认证。密钥与主机记录禁止提交。进入 deploy/scan，在板端将 known_hosts 放在安装脚本同目录，在服务器将 authorized_keys 放在 server.sh 同目录。server.sh 仅供首次配置，会创建受限账户并重载 Nginx。install.sh 会安装固定运动服务启动权限和看门狗，不要在日常前端更新中执行。已安装的看门狗位于 /opt/scan-console/watch.py。

只读检查：

```sh
systemctl is-active scan-web scan-link
systemctl status scan-motion --no-pager
curl -fsS http://127.0.0.1:18762/scan/state
journalctl -u scan-web -u scan-motion -n 60 --no-pager
```

空闲时 scan-motion 应为 inactive。先查状态再维护。console/check.py 和 deploy/scan/probe.py 会真实打开相机，仅供现场空闲时使用。纯离线测试不连接设备：

```sh
python laser_v1/test_step_guard.py
python tests/viewer_browser.py /path/to/cloud.ply /path/to/near.ply
```

浏览器测试依赖 Python Playwright 和本机 Chrome。使用模拟 API 和指定的真实 PLY，网络请求全部拦截。
