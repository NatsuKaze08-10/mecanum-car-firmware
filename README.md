# 机甲杯机器人电控代码

本仓库用于机甲杯机器人电控代码的 Git 版本管理。当前版本为**中期考核无编码器版**。

## 工程目录

| 目录 | 说明 |
|---|---|
| `wheel_web_remote/` | 4WD 80mm 麦轮 + 2×TB6612 + 35KG 舵机，ESP32-S3 手机网页遥控主工程 |
| `wheel_ao_complementary/` | 4WD 麦轮安全版：ESP32-S3 MCPWM 硬件互补输出，AO1/AO2、BO1/BO2 始终反相 |
| `arm_web_remote/` | 双机械臂 10 路独立舵机网页控制工程 |
| `serial_motor_test/` | 单个电机方向、串口调试测试 |
| `wheel_web_remote_serial_debug/` | 带串口调试信息的麦轮网页遥控版本 |

## 当前硬件

- 主控：ESP32-S3-DevKitC-1 N16R8
- 底盘：4WD 80mm 麦克纳姆轮，X 布局
- 电机：4×JGB37-520，12V，普通两线无编码器
- 驱动：2×TB6612FNG，双路驱动
- 电池：DUPU 3S 11.1V 2200mAh 25C，XT60
- 舵机：35KG 180° 数字舵机，信号 GPIO14，独立 6V BEC 供电
- 轮速控制：当前为开环 PWM，网页滑杆 20%–100%
- 遥控：ESP32-S3 Wi-Fi 热点 `MecanumCar`，网页 `http://192.168.4.1`

## 烧录

使用 Arduino IDE 打开对应工程目录中的 `.ino` 文件，开发板选择：

```text
ESP32S3 Dev Module
```

建议设置：

```text
Flash Size: 16MB
PSRAM: OPI PSRAM
USB CDC On Boot: Enabled
Upload Speed: 921600
```

## Git 版本管理

- 默认分支：`main`
- 功能开发分支：`feature/wheel-safety`（已合并到 `main`）
- 里程碑标签：`v1.0-midterm`
- 远端仓库：`origin`
- 本地裸仓库地址：`D:/Arduino/git-remotes/jijiabei_control.git`
- `.build/`、`.pio/`、`*.bin`、`*.hex` 等编译产物已通过 `.gitignore` 排除
- 每完成一个可测试功能就提交一次，例如：

```text
feat: 完成四轮网页遥控
feat: 加入 35KG 舵机角度控制
fix: 调整麦轮方向
docs: 更新舵机接线说明
```

常用检查命令：

```powershell
git status --short --branch
git log --oneline --decorate --graph --all
git branch -vv
git remote -v
git tag -n
git ls-remote origin
```

## 后续升级

中期考核后升级四个带 AB 相编码器的 JGB37-520 电机，再接入编码器 A/B、74LVC245 和 PI 闭环速度控制。