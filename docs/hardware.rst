实机接入与标定
==============

状态
----

目前完成软件准备和虚拟串口/视频回放测试，没有进行实物验证。
需要与电控同学确定相机型号、串口设备与波特率、固件格式、角度正方向、机械限位、弹速与急停方式。
完整 GNOME 桌面不是算法运行的必要条件。WSL 适合开发和仿真，实机还要单独验证 USB 稳定性与延迟。

USB 进入 WSL
------------

WSL 不会自动获得所有 Windows USB 设备。按微软官方 USB/IP 指南操作：
https://learn.microsoft.com/en-us/windows/wsl/connect-usb （2026-11-22 核对）。
先用 ``usbipd list`` 找到真实设备；管理员 ``usbipd bind --busid 实际总线号`` 后，
用 ``usbipd attach --wsl --busid 实际总线号`` 挂入。不要照抄其他人的总线号。
设备挂入 WSL 后暂时不能同时由 Windows 应用使用。不是所有 USB 相机都能在当前内核稳定工作，
看到 ``lsusb`` 不代表一定有可用的 ``/dev/videoX``。串口优先使用稳定的 ``/dev/serial/by-id/...``。
本次没有安装额外 USB 驱动或修改任何真实 USB 设备绑定。

相机预览与读帧检查
------------------

独立预览工具只需要 Python 和能显示窗口的 OpenCV，无需相机内参或 ROS。先试实际的设备号::

    python3 tools/preview_camera.py --source /dev/video0 --width 1280 --height 720 --fps 60 --fourcc MJPG --output recordings/camera-check

Windows 已有 OpenCV 时，用 ``python`` 和 ``--source 0`` 代替 ``python3`` 和 ``--source /dev/video0``。
按 Q 或 Esc 退出。默认预热 1 秒，之后采样约 10 秒。加入 ``--no-display`` 可测量关闭窗口时的读帧表现。
``camera_report.json`` 同时记录请求值、后端报告值和实测值，``camera_preview.png`` 保存最后一张原始图像。
读帧率按电脑实际经过的时间计算，包含预览的运行开销。读帧时间不包含曝光时刻信息，不能用于直接计算采图延迟。
若相机不支持请求的 MJPG 模式，可先去掉 ``--fourcc`` 再检查报告。使用 ``--video 路径`` 可按原视频帧率回放，
回放报告会标明来源，不能用于证明真相机实时采图。完整的实时演示可另用系统录屏录制。

相机内参
--------

先固定分辨率、焦距和曝光。在 Ubuntu 中确认相机能读帧，然后采集至少 15-25 张棋盘格照片，
覆盖四角、中心、不同距离和明显倾斜角度。避免所有照片正对相机或只在中心小范围移动。
columns/rows 指棋盘格内角点数，square-m 指实测单格边长（米），不是整板尺寸::

    source ~/Projects/robomini_sim/local/env.bash
    cd ~/Projects/robomini_vision
    python3 tools/capture_calibration.py --source /dev/video0 --output ~/camera-calibration
    python3 tools/calibrate_camera.py ~/camera-calibration --columns 9 --rows 6 --square-m 0.025 --output ~/camera.yaml
    python3 -m robomini_vision.camera --source /dev/video0 --calibration ~/camera.yaml --fps 60

9x6 与 25mm 只是示例，必须替换为自己的标定板。Space 保存，Q 退出。
工具会拒绝少于 12 张有效照片、图像尺寸混用、覆盖不足或 RMS 超过 1px 的标定。
还应查看逐图误差、独立拍摄的直线畸变与已知距离靶板，不要只看一个低 RMS。
运行分辨率必须和标定一致。更换镜头或焦距后重新标定。

坐标与机械参数
--------------

1. 世界坐标采用 X 横向、Y 朝向轮盘、Z 向上，轮盘法线平行 Y。轮盘若倾斜，先调整世界坐标。
2. pivot_world 是真实俯仰转轴的世界坐标，不是相机、底座或 SDF 链接原点。
3. camera_offset_body、muzzle_offset_body 都从该转轴量起，在零位机体坐标表达。
4. optical_to_body 是相机光学系（右/下/前）到机体的旋转矩阵；机械装歪时必须标定此矩阵。
5. base_yaw 是零位机体相对世界的朝向。imu_world_yaw_offset 将 IMU 的初始朝向参考对齐世界。
   姿态顺序 w,x,y,z；移动云台左右、上下各一小段，与编码器方向和视觉投影逐一核对。
6. 轮盘半径 rune_radius、灯条中心到靶中心 lamp_radius 必须按实际机构测量。
   测得若干靶中心 world X/Y/Z 后，可用 fit_wheel.py 拟合中心/半径；灯面与撞击面有厚度偏差。
7. 实测枪口弹速、图像到执行的延迟、云台跟随误差。controller_latency 不是可直接照搬的常数。
   真球阻力需用实际落点拟合；当前无阻力弹道不能保证实物命中。

将 measured.yaml 复制自 config/hardware.yaml 并填写。确认所有参数后才将 calibrated 改为 true。
真实相机不要使用仿真内参，真实云台不要使用仿真尺寸。

串口协议与电控协作
------------------

本项目提出的是可修改的 V1 对接协议，双方必须统一后才能通信。详见 firmware/vision_protocol.h。
PC 端：``python3 -m robomini_vision.serial_bridge --port /dev/serial/by-id/实际设备``。
默认仅回传反馈并发送 mode0，禁止运动/发射。115200、8N1、100Hz 为当前默认。

帧格式：A5 5A，version:u8=1，type:u8，payload_length:u16，sequence:u16，payload，CRC:u16。
全部小端，CRC16-Modbus 初值 FFFF 多项式 A001，覆盖 version 至 payload 末尾，不含 A5 5A。
type1 指令 payload25 字节：mode:u8，yaw/yaw_vel/yaw_acc/pitch/pitch_vel/pitch_acc 各 float32。
type2 反馈 payload39 字节：mode:u8，qw/qx/qy/qz/yaw/yaw_vel/pitch/pitch_vel/bullet_speed
各 float32，bullet_count:u16。角度 rad，角速度 rad/s，加速度 rad/s²，弹速 m/s。
完整指令帧35字节，完整反馈帧49字节。

mode0 空闲，mode1 瞄准，mode2 单发；反馈 mode0 表示本地禁止，mode1 表示允许自瞄。
PC 对过期反馈、过期指令、非法浮点、越界角度发 mode0；mode2 仅发送一个串口周期。
MCU 必须去重序号、独立限制发射频率不超过 3Hz，并在最多150ms无有效指令时清发射/停机。
CRC 只检查传输差错，不代表机器人可以绕过本地遥控、限位或物理急停。

分步联调
--------

先拆开发射动力或保持电控物理禁发射，验证串口只读反馈和相机显示。
真实视觉节点显式指定 hardware 配置（不要继承 use_sim_time=true）::

    ros2 run robomini_vision vision_node --ros-args -p geometry_config:=/home/hsr/measured.yaml -p display:=true

确认静态角度、IMU、限位、丢图停发射、拔线停机后，再仅对串口桥增加 --enable-motion，仍保持 allow-fire 关闭。
先用低速小角度移动核对方向。实测弹道后，电控已接好物理急停并现场确认，才考虑同时显式启用
串口 --allow-fire 与视觉 -p auto_fire:=true。这里是软件接口说明，尚未执行任何实物使能。

最小联调记录表
--------------

记录相机型号/序列号/分辨率/曝光、内参文件与 RMS、机械尺寸与外参、IMU 参考、串口固件版本、
弹速均值和标准差、端到端延迟、目标距离、指令/实际角度、落点误差、丢图/拔线/急停结果。
把现场数据和实际故障写入 Git，不要只保存成功的视频。
