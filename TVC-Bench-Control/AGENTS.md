# TVC Bench Control 工程约定

- 路径 `D:\Code\TVC-Bench-Control`。主入口 `TVC-Bench-Control.ino`，首行版本与 `Protocol.h` 中的 `kVersion` 同步。
- 工程用于固定双轴台架。旧设备以 `C:\Projects\工作台\01_硬件飞控\TVC_Electronics` 的 2.5.12 真实源码为参考；旧工程和旧 Studio 不随本工程修改。当前任务要求不用仿真和 Computer Use，验证使用命令行、真实固件头文件和 ESP32 构建。
- 舵轴真角度由机械参考、两端实测角度与 PWM 成对标定。滤波姿态、舵机指令、写入脉宽、模型力矩、真实传感反馈保持独立语义。不把命令写入当成机构到位。
- 两路 IMU 存在同一 I²C，总重心实时计算依赖质量/几何资料和滑块位移。GPIO1 是新增预留位移反馈，未实物核验。旧电调、舵轴与 IMU 标定不可直接套用。电机没有已确认的测速输入。
- 目标测试聚焦用户现象。主机构建 `g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror tests/control_test.cpp -o build/control_test.exe`；串口协议检查 `node tests/serial_test.mjs`。实际 ESP32-S3 构建目标与本地控制台入口见 README。烧录和实物运行与构建是独立环节。

- 2026-11-28，实际 ESP32-S3 3.3.12 目标构建通过，产物在 build/esp32s3。C++ 与 Node 的重点路径验证通过。网页 USB 授权、舵机真实角度、推力闭环与滑块传感器是待验收的实物项。
- 0.1.1 的控制台同时显示双 IMU 姿态，可将无推力手动模式的实测角度与冻结的遥测帧配对。内环 D 项基于 IMU 实际采样间隔。实测记录需要现场读数。电调进入有效推力区时暂停加速度计重力修正，退出 350 ms 后才恢复。0.1.1 编译日志为 build/esp32-compile-0.1.1-imu.log。

- 方位的历史证据在旧 Studio 的 real_runs 下。tools/angle_report.py 可从两段旧 2.5.12 的共 3,397 帧记录，或从本工程导出的实测 NDJSON，重算角度与 PWM 对照。未从日志推断实物轴角。

- 三维视图读取静态 CAD 和真实遥测，导入脚本为 tools/import_cad.py。它不启动仿真。CAD 方位参考差通过 body_reference 与正俯仰推力切向计算，两轴倾角用重力向量求解轴承角。旧录制显示为未实物标定的逻辑角。用 node tests/cad_pose_test.mjs 核对坐标和六套网格。

- 0.1.2 增加 cg_axis_body 遥测。控制台按固件轴方向与 CAD 导轨的一致性显示滑架位移，位置来源仍以 cg_source 为准。

- tools/tracking_report.py 只读现有记录。新固件自动跟踪统计使用机载 IMU 估计，独立测角点与滑块实测信号另外列出。2026-11-28 的七份旧 Studio 录制都早于本工程刷写，不能作为新版实物闭环验收证据。

- 0.1.3 在滑块点动时同步采集位移、指令 PWM 和稳定 ADC。三点校验后整包保存，写失败保留已生效标定。自动平衡、前馈和遥测用 120 ms 位移有效期，测试入口是 tests/control_test.cpp。

- 0.1.4 新增可选 Wi-Fi 只读遥测。默认无 AP 密码，固件保持 Wi-Fi 关闭。tools/serve.py 提供本机回环 SSE，浏览器无线只读模式禁用操作按钮。旧 Studio 凭据不导入。

- 姿态图位于 tools/tracking-view.mjs。显示真实遥测的 IMU 估计、目标和适用模式下的限速参考。实时保留 30 秒，录制滑块与三维视图共用。旧录制不推断目标，断帧不连线。

- 0.1.5 自动、预览和解锁返回实际拒绝条件。thrust_capped 和 torque_shortfall 分别记录推力请求超限与请求/模型力矩偏差，均不代表实物反馈。

- 俯仰无动作排查优先读取 tracking_report.py 的 preview_outputs，区分逻辑角、写入脉宽和机构实际角度。20261127 的两段自动未解锁记录各有 0/113 和 1/127 帧的俯仰指令落在逻辑中位 ±0.5° 内。窄方位分配用例仅验证代码输出。

- 0.1.6 的状态和配置帧共用 boot、config_rev。USB/Wi-Fi 可录下配置快照，tracking_report.py 按启动编号和配置变化切段。缺少快照保持显式，旧记录仍可读取。

- 现场测角导出与遥测录制使用同一启动编号和配置版本。仅在两者完全匹配时附上参数快照，旧测角记录仍可导入。此项只改本地控制台与离线报告，固件为 0.1.6。

- 用户要求重点核对实物舵角对应。控制台从匹配配置显示三点映射及两侧斜率，并把写入 PWM 反算成标定角。该角是映射估计，现场实测角单独保存，离线报告从快照重算偏差。固件仍为 0.1.6。

- 0.1.7 使用角度外环和机体系角速率内环。bodyRateTarget 将两向倾角变化率结合实测 Z 轴角速度反解成机体系 XY 目标，内环陀螺反馈与请求力矩共用机体系。倾角速率旧遥测语义保留，新增 body_rate_dps 和 body_rate_goal_dps。两轴非零倾角用微小刚体旋转差分验证，实物待验收。

- 2026-11-28 后台 Chrome 实际页面初始化、WebGL 显示、固定串口测试帧与映射表核对通过，截图与结果在 build/ui-check。自动化仅使用隔离浏览器配置，完成后进程退出。现场舵角数据、滑块反馈和新固件物理跟踪尚待核验，功能状态以 README 当前交付表为准。


- 0.1.8 将可选 Wi-Fi 扩展为双向控制，与 USB 共用 CommandRouter、CRC、ACK 和续租。控制权由首条成功写入/动作的连接持有，任意连接 stop 可释放，owner 断开会停止活动输出，旁观端不续租。两端读取配置和状态不取得控制权。历史 0.1.4 的只读限制已被这一版本替代。
- tools/serve.py 静态资源根目录是 tools 本身。GET /wifi-telemetry 的 transport 首帧给本次 session，POST /wifi-command/<session> 发送原始单行 CRC 指令，POST /wifi-close/<session> 关闭，ACK 从 SSE 返回。网页统一使用 BenchSerial，WifiPort 提供相同流接口。测试入口为 node tests/wifi_port_test.mjs 与 tests/control_test.cpp 的路由断言。
- 0.1.8 默认与启用 Wi-Fi 的 ESP32-S3 构建均通过。后台 Chrome 经实际 Python HTTP/SSE 桥接，核对固定测试帧的角度反算、停止 ACK 和断开状态，结果在 build/ui-check/wifi-result.json。桥接初稿由 DeepSeek 返回代码后人工整合，原子代理工具调用未成功写入文件。旧工程未修改，新板卡刷写、真实热点、舵角与姿态跟踪仍待现场验证。


- 0.1.9 的外环限幅反馈使用同一姿态的倾角/机体系角速率变换。内环限幅先得到机体系可交付速率，再经 Attitude::tiltRateFromBody 返回外环。不能按相同轴号直接把内环限幅当成倾角轴限幅。10°/10° 的跨轴积分回归以及足够输出时仍正常积分的对照在 tests/control_test.cpp。实物增益与实际角度仍未验收。


- 2026-11-28 本次获用户明确授权创建新分支、推送 GitHub、发布 ZIP，并接入 Studio。目标仓库 frc6487-huangzeyuan/TVC-Flight-Controller，分支 codex/bench-control-0.1.9，新工程放在 TVC-Bench-Control 子目录。build/publish 是隔离发布 checkout，保留旧源码和 Studio 已有改动。
- tools/package_release.py 仅打包源码、控制台及指定的默认 ESP32 构建。排除 build、.git、缓存、WifiSettings.h，Wi-Fi 测试密码镜像不发布。发布仍为实物验收前预发布。
- Studio 资源由本目录 tools 同步至 app/device_console/bench，Wi-Fi endpoint 依据模块 URL 解析，因此独立页面与 Studio 前缀均可工作。iframe 以同源 tvc-bench-link 报连接状态，父页可用 tvc-bench-stop 断开。
