# TVC 飞控工程

- Arduino 主控入口为 `TVC_Electronics.ino`；构建依赖和操作说明见 `README.md`、`README_云台回中.md`。
- 该工程与仿真实验台的 `firmware/TVC_Electronics` 子模块使用同一独立飞控仓库；修改时核对各自提交和工作区，避免覆盖已有改动。
- `NetworkSecrets.h` 是本地配置，不要提交；使用 `NetworkSecrets.example.h` 作为模板。
- 仿真或编译成功不代表硬件已经标定或验证。上传故障先核对当前端口及下载模式，设备端口号可能变化。
- 用户已将 IMU 和 ESP32 水平安装，箭体目标仍为竖直；两块 IMU 的板面朝向和 X/Y 轴与箭体的对应关系尚待确认，不能据此猜测控制方向。
- 2026-10-30 遥测中 IMU2 为 `WAIT_INT`、零采样，配置的中断输入为 GPIO8；需结合实际 INT 接线和实时数据排查，不能把 `CALIBRATION_DATA` 简化为安装角度问题。
- IMU2 当前实现仅在 GPIO8 检测到上升沿后读取采样；遥测未暴露原始中断计数，`WAIT_INT` 本身无法区分中断未到与采集任务未处理。串口连接被占用时不能同时由另一程序读取。
- 2026-10-30 COM9 实测飞控协议握手成功，IMU2 仍为 `WAIT_INT`、零采样；IMU1 独立串口同时无回复。需要进一步观测 GPIO8 与 IMU 中断状态，不能仅凭两项故障推断共因。
- 独立轮询测试位于 `tools/IMU2_I2C_Read_Test/`，只测试本地 IMU2 的 I²C 原始数据；烧录会替换飞控，测试后需重刷主控固件。


- 2026-11-28 用户授权的新分支 codex/bench-control-0.1.9 在 TVC-Bench-Control 子目录新增独立双环台架控制器。新版入口与构建规则见该目录 AGENTS.md 和 README.md，根目录旧飞控保持原有结构。新版 Release 标签 bench-control-v0.1.9，实物验收前按预发布处理。
