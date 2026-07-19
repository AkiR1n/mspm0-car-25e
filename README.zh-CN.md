# MSPM0 2025 E 题小车工程

这是面向 2025 年全国大学生电子设计竞赛 E 题、天猛星 MSPM0G3507
开发板和当前差速小车底盘建立的独立工程。工程从已验证的
`mspm0-car-template` 复制初始化，保留底层驱动、控制模块、FreeRTOS
任务框架和默认安全机制。

2025 E 题的 1～5 圈选择、逆时针循迹、计时、圈数统计以及与瞄准模块同步
等比赛逻辑将在本仓库的应用层实现；原模板仓库继续作为通用上游基线。

## 已包含模块

- FreeRTOS 多任务框架和集中任务参数
- 双电机方向、PWM、正交编码器和轮速闭环
- 差速底盘速度解算、轮速 PID、七点观测和 100 Hz BMI088 横向/横摆控制器
- 七路数字循迹传感器
- Bosch BMI08x SensorAPI 驱动的 BMI088 SPI 后端
- 400 Hz 陀螺仪 DRDY 中断和 1 MHz 硬件时间戳
- 启动零偏校准、在线静止判定和 x-io Fusion yaw 管线
- I2C OLED、四个按键、LED 和 PA2 高电平有效蜂鸣器
- UART0 有线控制台和 UART1 无线串口镜像
- SysConfig、CMake、VS Code、J-Link 和主机单元测试

板载 W25Q128 与 BMI088 共用 SPI1。模板不使用外部 Flash，但仍将
`PB6/FLASH_CS` 配置为高电平输出，避免未选中的 Flash 干扰 MISO。

## 默认安全行为

- 复位后进入 `IDLE`，方向脚和 PWM 均保持停车状态。
- `ESTOP` 会锁存，只有串口 `clear` 可以清除。
- `twist` 和 `motor` 手动命令 250 ms 未刷新会自动停车。
- BMI088 未 ready 或存在 fault 时，yaw 模式不输出电机命令。
- 循迹模式丢线、灰度图样异常或 BMI088 异常时立即停车。
- 普通循迹默认 `0.05 m/s`，显式运行范围为 `0.05～1.00 m/s`；高速仍只能在
  有界安全场地执行。
- 控制任务统一进行线速度和角速度限幅。

首次电机测试必须抬起车轮。仓库中的电机方向、编码器方向、PID 和前馈
参数来自当前实车，不应直接视为另一辆车的最终参数。

## 环境要求

- `~/ti/mspm0_sdk_2_10_00_04`
- `/opt/ccstudio/ccs/utils/sysconfig_1.26.0/sysconfig_cli.sh`
- ARM GCC、CMake 3.25+、Ninja
- J-Link 或其他支持 MSPM0G3507 的下载器
- Python 3；IMU 静态工具还需要 `pyserial`

SDK 和 SysConfig 路径可通过 `MSPM0_SDK_PATH`、`SYSCONFIG_CLI` 覆盖。

## 生成和编译

```sh
./tools/generate_sysconfig.sh
./tools/build.sh Debug
cmake --build build --target hex
```

固件输出为 `build/mspm0_car_25e.elf`。控制算法主机测试：

```sh
./tools/test.sh
```

VS Code 中还提供 `syscfg`、`build`、`build-min-size`、`flash-jlink`、
`serial` 和 `imu-static-check` 任务。

## 串口命令

UART0 和 UART1 均为 115200、8-N-1。

```text
help                         命令列表
status                       系统状态快照
stop                         停车并回到 IDLE
estop                        锁存急停
clear                        清除急停并回到 IDLE
twist,<m/s>,<rad/s>          带超时的底盘速度命令
motor,<左轮m/s>,<右轮m/s>    带超时的左右轮速命令
mode,line                    进入循迹模式
line,start,<0.05..1.00m/s>   设置速度并原子进入循迹模式
yaw,<角度>                   IMU ready 后执行航向保持
imu / bmi088 / encoder / line IMU 状态、BMI088 原始值和传感器诊断
buttons                      当前按键掩码和最后一次短按/长按事件
e25                          E25 任务状态、圈数、顶点、相位和故障
e25,laps,<1..5>              选择目标圈数
e25,arm / e25,start[,N]      进入准备状态 / 启动指定圈数任务
e25,reset                    明确复位到 E25 READY
diag,stream,<1..50>          开启网页使用的 COBS+CRC16 遥测
diag,off                     关闭机器遥测流
taskstat / uartstat / config 运行状态和配置
```

`motor` 参数是轮速，不是裸 PWM 占空比。

运行时调参只在 `IDLE`、无有效运动命令且双轮实测速度均低于 `0.01 m/s`
时接受。新控制器使用 `line_kp`（横向增益）、`line_max_w`、
`line_gyro_damping`、`line_heading_kp`、`line_sensor_pitch_mm`、
`line_lookahead` 和 `line_max_heading_deg`；另有 `right_fwd_scale` 与
`e25_cruise`。`line_ki`、`line_kd` 仅为旧 PID 协议兼容字段，不再参与新闭环。
所有修改只驻留 RAM，复位恢复编译默认值。

VS Code 已提供 `cmsis-dap-info`、`flash-cmsis-dap`、`reset-cmsis-dap`、
`serial-cmsis-dap` 和 `imu-static-check-cmsis-dap` 任务。运行识别、刷写或
复位任务前，需要先终止无线串口任务。

## 文档

- [系统架构](docs/ARCHITECTURE.md)
- [BMI088 横向控制器](docs/LATERAL_CONTROLLER.md)
- [E25 任务状态机设计](docs/E25_SOFTWARE_DESIGN.md)
- [PC/Radxa 诊断遥测协议](docs/DIAGNOSTIC_PROTOCOL.md)
- [GPIO 对照表](docs/GPIO_MAP.md)
- [无线 CMSIS-DAP 接线与使用](docs/WIRELESS_DAPLINK.md)
- [首次上电检查](docs/BRINGUP_CHECKLIST.md)
- [移植和改车指南](docs/PORTING_GUIDE.md)
- [构建与实板验证记录](docs/VALIDATION.md)
