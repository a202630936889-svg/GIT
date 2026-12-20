ROBOMINI 2027 视觉中期项目
========================

这是图像驱动的 ROS 2 视觉工程，提供灯效分类、PnP 位姿、转角计算、短时运动预测、
抛物线补偿、四阶段仿真、独立录像评估，以及相机和串口的实机接入准备。
默认不自动发射。仿真成绩是本机测试结果，正式考核由组委会评审。

环境与目录
----------

* Ubuntu 24.04 / WSL 2（此机器的发行版存放在 D:\WSL\Ubuntu-24.04）。
* ROS 2 Jazzy / Gazebo Harmonic / OpenCV / NumPy / SciPy / PyYAML / Pillow / pyserial。
* 视觉仓库：``/home/hsr/Projects/robomini_vision``。
* 官方仿真：``/home/hsr/Projects/robomini_sim``，来自 https://github.com/tianze-dev/robomini_sim 。
* 仿真使用官方模型、碰撞、计分和控制插件，视觉源代码在独立仓库内。
* 仿真提供的 ``robomini_interfaces`` 是本包的编译和运行依赖。

开始使用
--------

Windows 输出目录里的“仿真识别预览”“仿真自动击打”“一键四阶段验收”均可直接双击。
三者会启动并管理自己的仿真，请先关掉之前打开的仿真终端。一个 ROS 域内只允许一个视觉控制器。
关闭终端或按 Ctrl+C 停止；不要同时运行多个击打程序。

Ubuntu 终端等价命令::

    cd ~/Projects/robomini_vision
    bash scripts/run_simulation.bash observe blue
    bash scripts/run_simulation.bash auto blue
    bash scripts/run_simulation.bash assess blue ~/Projects/robomini_vision/recordings/my-run

红方把 ``blue`` 改为 ``red``。验收命令会复位虚拟世界，输出 result.json、原始事件、
逐帧状态、截图和 demonstration.mp4。录像按真实墙钟时间以 20fps 采样；画面同时显示仿真时间。
一轮结束后自动停止视觉和仿真。

如果仿真已经单独启动，另开终端运行::

    source ~/Projects/robomini_sim/local/env.bash
    ros2 run robomini_vision vision_node --ros-args -p use_sim_time:=true -p display:=true

上式只跟踪，不发射。仅在虚拟仿真中需要发射时增加 ``-p auto_fire:=true``。
红方还需 ``-p geometry_config:=/home/hsr/Projects/robomini_vision/config/simulation_red.yaml``。

算法结构
--------

``core.py`` 没有 ROS 依赖。HSV 分割后提取矩形灯条，以尺寸、长宽比、对称性和朝向筛选组合。
四条灯为待激活，两条对称灯为已激活。四个灯条中心用于 IPPE 平面 PnP；标定平面用于独立的
射线交点定位和深度一致性检查。两种方法都使用实测或 CAD 标定参数。

相机坐标为右、下、前；世界 Z 向上，轮盘在 Y 为常数的平面。机体前向为 +Y，云台旋转为
Rz(base_yaw+yaw) Rx(pitch)。camera_offset_body 与 muzzle_offset_body 均相对真实俯仰转轴。
optical_to_body 可配置，默认相机前向对齐机体 +Y。所有角度用弧度，长度用米，时间用秒。

五叶轮盘的观测角以 2pi/5 为周期展开，处理命中后目标切换；用 0.30 秒局部窗口拟合速度，
必要时使用正则化二次模型估计加速度。预测控制延迟和弹丸飞行时间后的目标位置。
枪口随云台运动，因此迭代计算低弹道解。发射还要求稳定观测、图像新鲜、云台对准及间隔满足。
``/vision/status`` 中的 delta_yaw / delta_pitch 是从当前朝向到指令朝向的转角。

``vision_node`` 只订阅图像、内参、云台反馈，不订阅 /rune/state、/rune/hit、/score。
``assessment.py`` 单独读取真值评估，只启动/停止仿真控制器并记录结果，真值不传给瞄准算法。

已知局限
--------

* 十字灯具有 90 度旋转对称性，PnP 的平移可用，绕靶法线的绝对旋转存在歧义；不能声称辨认了唯一靶面朝向。
* 平面先验和半径来自已标定场地，不适用于未标定、倾斜或移动的轮盘。
* HSV 阈值针对仿真，真实灯亮度、曝光、反光、遮挡、运动模糊需采集样本后调整。
* 局部多项式不是对大能量整周期参数的完整辨识，高延迟或长时间遮挡时应禁止发射。
* 弹道为无空气阻力模型。真实乒乓球受阻力、转速和弹速波动影响，必须实测补偿。
* 已验证串口伪终端和相机视频回放，尚未连接真实电控、相机和发射机构。
* 本机性能数据对应当前 Windows 主机/RTX 5060，不能当作 RedmiBook i5-13500H 的测量数据。

测试与修改
----------

修改 core.py / node.py 后执行::

    source ~/Projects/robomini_sim/local/env.bash
    cd ~/Projects/robomini_vision
    python3 -m unittest discover -s tests -v
    bash scripts/build.bash

测试包含颜色/旋转/尺度/噪声灯效、已知投影 PnP、安装转轴、IMU 初始参考、五叶切换、
加速运动预测、弹道正向落点、CRC/分包/错包恢复、串口单次发射和超时、标定与圆拟合。
独立评估的 classification 是近似逐帧匹配统计，受渲染灯效延迟、遮挡、视野和时间同步影响，
不等同于正式考核的识别准确率。PnP 误差以灯面中心为参考，平面位置误差以撞击靶面中心为参考。
仿真 /sim/reset 可能保留累计发射基线；result.json 同时保留 baseline_score 和按反馈增量统计的 measured_shots。

实机接入
--------

首次接相机时可先用 ``tools/preview_camera.py`` 独立查看实时画面、实际读帧率和帧间隔，
并保存截图及 JSON。这个工具只依赖 Python 与 OpenCV，接线和用法见 ``docs/hardware.rst``。

详见 docs/hardware.rst 和 firmware/vision_protocol.h。
config/hardware.yaml 的 calibrated=false，串口默认不开运动、不开发射。
先验证相机内参、相机/枪管外参、轮盘中心和半径、IMU 参考、弹速、延迟、限位及急停，再启用运动。
本项目提出的串口格式必须由电控端共同实现；它不是组委会强制协议，也不保证兼容现有固件。

版本与提交
----------

本地 Git 已管理代码；交付含完整 Git bundle 和源码 ZIP。恢复 bundle::

    git clone /path/to/robomini_vision.bundle robomini_vision
    cd robomini_vision
    git log --oneline

目前没有远程仓库。创建自己的 GitHub/Gitee 空仓库后，可按个人账号身份设置远程并推送，
将真实仓库网址交给组长。不要把官方仿真仓库地址当成自己的算法代码地址。
记录每次改进和实际测试，不能把尚未接入的实机写成已验收。

中期复核与动态位姿
------------------

在仓库根目录执行以下命令，RUN 为一次新版仿真验收的输出目录。导出工具会重新生成该目录内的 pose.mp4 和 pose.json。::

    python3 -m tools.export_pose "$RUN" --mode small

* frames.json 记录每个视频帧的零基序号、图像仿真时间、阶段与已绘制的计分。
  导出取指定阶段第一次连续出现的片段，同一图像可能对应多个录像帧。
  图像时间必须与 observations.jsonl 内的视觉状态完全对应，无解时留空。
  旋转向量存在对称性歧义，指令为图像处理时记录的最近一次指令，单独标注时间。
* result.json 的 passed 表示仿真结果，video.complete 单独表示写入的末帧是否显示全部计分。
  计分完成后最多等待 3 秒，正常保留约 1 秒最终计分画面。仍应解码成片复核。
* diagnostics 对照有效命中统计前 150 ms 内的漏检，不剔除这些样本。
  时间关联不能单独证明遮挡。processing_ms 不含完整传输与显示延迟。

评审版验证
----------

在仓库根目录运行。除 ROS 环境外，视频导出还使用 ffmpeg、Pillow 和 Noto Sans CJK 字体。::

    source ~/Projects/robomini_sim/local/env.bash
    python3 -m pytest -q
    python3 -m tools.replay_regression > regression.json

tests/fixtures/audit02 保存了 15 张蓝方原始仿真图。baseline.json 为 a50fcf6
版本检测器的输出，每条依次为状态和像素中心 x、y。比对时要求数量、状态相同，
中心距离不超过 2 像素，检测不可重复匹配。空帧也参加测试。基线不是人工真值。
工具在原图不一致时返回非零状态。扰动差异完整写入 JSON，并由 pytest 单独检查。

要生成新的一轮蓝方录像，可选用无界面模式。请使用新的 RUN 目录。::

    RUN="$PWD/recordings/blue-$(date +%Y%m%d-%H%M%S)"
    ROBOMINI_HEADLESS=1 bash scripts/run_simulation.bash assess blue "$RUN"
    python3 -m tools.export_review "$RUN" "$RUN/review"
    python3 -m tools.export_pose "$RUN" --mode small

export_review 在原始画面上方加注中文阶段和计分，单独导出首次连续随机固定靶
区间的灯效识别片段。第 02 题为 MaixVision 板端 camera_capture.py 示例的独立实拍。
仿真退出时由 ROS launch 统一通知各节点结束。官方仿真源码未改动。
