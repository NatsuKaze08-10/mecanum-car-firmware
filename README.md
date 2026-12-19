# 机甲杯 RoboMini · 麦轮车 ESP32-S3 固件（完整 Git 仓库）

> 用途：把麦轮车的电控固件完整交接给下一位开发者 / AI。
> 整理时间：2026-12-19 ｜ 基线固件：`wheel_v2`（已实车确认可驱动） ｜ 升级固件：`wheel_v3`（iBUS + 双向串口，已编译）
> 2026-12-17 晚已完成实车联调并确认车辆可以正常移动，硬件故障已经排除。接线安全提醒仍见第 6 节。
> Git 存档：旧版 5 个提交与 `v1.0-midterm` 标签原样保留，并追加本次 3 个程序提交与仓库地址说明提交，当前共 9 个提交。

---

## 1. 项目概览

| 项 | 内容 |
|---|---|
| 车型 | 4WD 麦克纳姆轮（X 布局），4 × JGB37-520 12V 减速电机，4 × 80 mm 麦轮 |
| 主控 | ESP32-S3 DevKitC-1（16 MB Flash / OPI PSRAM / 原生 USB + CH343 串口） |
| 驱动 | 2 × TB6612FNG：**TB#1** 管左前 FL(A) + 左后 RL(B)，**TB#2** 管右前 FR(A) + 右后 RR(B) |
| 舵机 | 1 × 云台舵机（代码注释称 35KG 级），信号 GPIO14，需独立 5–6V BEC 供电 |
| 遥控 | Wi-Fi AP 网页摇杆、FS-iA6B iBUS（GPIO47）、USB-CDC 串口命令 |
| Wi-Fi | SSID `MecanumCar`，密码 `12345678`，网页 `http://192.168.4.1` |
| 电池 | DUPU 3S 1P 11.1V 2200mAh（24.42Wh），满电 12.6V，直连两块 TB6612 的 VM |
| 编码器 / iBUS | 编码器引脚预留未用；wheel_v3 已启用 GPIO47 iBUS |

## 2. 仓库结构

本仓库把旧版 v1.0 的 Git 历史与本次中期提交版合并在一起，旧工程目录保持原样：

```text
mecanum_car_firmware/
├── README.md                          # 本文件（交接主文档）
├── .gitignore
├── firmware/
│   ├── wheel_v2/
│   │   └── wheel_v2.ino               # 本次提交基线固件（已实车确认可驱动）
│   └── wheel_v3/
│       └── wheel_v3.ino               # 本次提交升级固件（iBUS + 双向串口，已编译）
├── prebuilt/
│   ├── wheel_v2.ino.bin               # 基线应用镜像（958,880 B）
│   └── wheel_v3.ino.bin               # 升级应用镜像（978,128 B）
├── tools/
│   └── serial_demo.py                 # 电脑端串口命令演示脚本
├── docs/
│   └── 机甲杯轮子接线表.docx            # 队伍原版接线表
├── arm_web_remote/                    # 旧版：双机械臂 10 路舵机网页控制
├── serial_motor_test/                 # 旧版：单电机方向与串口测试
├── wheel_ao_complementary/            # 旧版：MCPWM 互补输出麦轮安全版
├── wheel_web_remote/                  # 旧版：麦轮网页遥控
└── wheel_web_remote_serial_debug/     # 旧版：带串口调试的麦轮网页遥控
```

> Arduino 要求 `.ino` 与所在文件夹同名：`firmware/wheel_v2/wheel_v2.ino` 与 `firmware/wheel_v3/wheel_v3.ino` 均已满足，可直接编译。
> 旧版工程目录保留用于版本追溯；最终中期提交以 `firmware/`、`prebuilt/`、`tools/` 和 `docs/` 为准。

## 3. 硬件接线

### 3.1 引脚分配（必须与源码顶部常量一致）

| 轮子 | 驱动板 / 通道 | PWM（恒高） | IN1 | IN2 | 电机输出 |
|---|---|---|---|---|---|
| 左前 FL | TB#1 A 路 | GPIO4 | GPIO5 | GPIO6 | AO1 / AO2 |
| 左后 RL | TB#1 B 路 | GPIO17 | GPIO18 | GPIO21 | BO1 / BO2 |
| 右前 FR | TB#2 A 路 | GPIO7 | GPIO15 | GPIO16 | AO1 / AO2 |
| 右后 RR | TB#2 B 路 | GPIO38 | GPIO39 | GPIO40 | BO1 / BO2 |
| 舵机 | — | — | 信号 GPIO14 | — | — |

### 3.2 电源与逻辑

| 连接 | 说明 |
|---|---|
| 3S 电池 XT60+ →（15A 保险丝 → 20A 开关）→ 两块 TB 的 **VM** | 3S 满电 12.6V，TB6612 VM 上限 13.5V（绝对 15V），**不要用 4S/16.8V 直连** |
| 3S 电池 − → 公共 GND | 电池负极、两块 TB 的 GND、ESP32 GND 必须共地 |
| ESP32 3V3 → 两块 TB 的 **VCC** 和 **STBY** | VCC 上限 6V，绝对不能碰 VM/12V；STBY 悬空则四路无输出 |
| 5V 5A 降压（OUT+）→ ESP32 5V | 装车后给主控供电；台面调试直接插 USB 即可 |
| 舵机红线 → 独立 5–6V BEC（≥5A） | **不要**接 ESP32 的 3V3/5V 或 TB 的 VCC |
| 编码器 A/B、iBUS | 编码器引脚预留未用；FS-iA6B iBUS 在 wheel_v3 中接入 GPIO47 |

### 3.3 排查历史时的两条铁律

1. 接线前一定先量：**电池转接线极性**（红对黑应为 +11.1~12.6V）、**TB 的 VM↔VCC 不得导通**、**TB 的 VCC↔GND 不得短路**。
2. **任何可疑的 TB6612 模块，在接新 ESP32 之前必须先换掉或隔离**——已损坏的 TB 可能内部把 VM 与逻辑引脚短接，把 12V 倒灌进 ESP32 的 3V3 轨，连续烧板。

## 4. 固件说明（wheel_v2 基线与 wheel_v3 升级）

### 4.1 控制方式

- **AO 互补（locked-antiphase）驱动**：
  - `PWM` 脚由 GPIO 拉高并保持 **恒 3.3V**（GPIO4 / 7 / 17 / 38），不再输出 PWM；
  - 每个电机的 `IN1 / IN2` 各占一个 LEDC 通道（8 通道显式分配：FL=0/1, FR=2/3, RL=4/5, RR=6/7），频率 **20 kHz**、8-bit；
  - 驱动时两路互补：`dutyA = round((v+1)×127.5)`，`dutyB = 255 − dutyA`，平均电压 = v × VM；
  - **停止默认是短接刹车**（`STOP_USE_ACTIVE_BRAKE = true`）：`IN1 = IN2 = HIGH`，TB6612 输出端被拉低。
  - 设为 `false` 则滑行停止（IN1=IN2=LOW，输出高阻）。
- **舵机**：因 8 路 LEDC 已被电机占满，舵机改用 **MCPWM**（group 0），50 Hz、脉宽 600–2400 µs（对应 10°–170°），默认 90°。
- **安全机制**：
  - 指令看门狗：收到过 `/cmd` 后 500 ms 未刷新 → `enterSafeStop()` 一次（打印 `Command timeout, stopping motors`）；
  - `/cmd`、`/servo` 参数严格解析（空串/非数字/NaN/inf → HTTP 400 并立即安全停车）；
  - 启动时 `validatePinMap()` 检查重复引脚、非法 GPIO；LEDC attach 失败会串口打印具体电机与引脚，并使 `/status` 的 `motor_ready` 变为 `false`；
  - 上电即调用 `stopAll()`（刹车）。
- **运动学**：`applyMix()` 为标准 X 布局麦轮公式；符号约定为 `x>0` 向右平移、`y>0` 前进、`r>0` 左转（逆时针）。**横移方向需实车确认**（见 6.3）。

### 4.2 网页接口

| 路径 | 方法 | 说明 |
|---|---|---|
| `/` | GET | 内嵌手机端遥控页面（摇杆 / 转台滑杆 / 急停 / 轮速条 20–100%） |
| `/cmd?x=&y=&r=&s=` | GET | x 横移 −1~1，y 前进 −1~1，r 旋转 −1~1，s 速度比例 0.20~1.00 |
| `/servo?angle=` | GET | 舵机角度 10–170 |
| `/status` | GET | 返回 `{"angle":..,"speed":..,"motor_ready":true/false}` |
| `/stop` | GET/POST | 立即停车 |

页面每 80 ms 自动发送一次 `/cmd`；松手发送全 0；页面隐藏或关闭时触发 `/stop`。

### 4.3 相对旧版（v1 / wheel_web_remote）的注意点

- 旧固件的接法不同：`PWM` 由 GPIO 输出 LEDC 占空比、`IN1/IN2` 是静态方向电平。**v2 是反过来的**（PWM 恒高、IN1/IN2 出互补 PWM）。同一套引脚接线不用改，但测量时的预期电平完全不同，不要拿旧经验套 v2。
- 当前固件默认 `speedScale = 1.00` 且**没有斜坡加速**（v1 的 `rampWheels()` 被删除）。上车第一次推杆前，**先把网页底部轮速条拉到 20–30%**（见 6.3 待办 ①）。

### 4.4 wheel_v3 新增能力（2026-12-18）

wheel_v3 保留 wheel_v2 中已验证的电机、舵机和网页控制逻辑，并增加两项能力。

- **FS-iA6B iBUS 接收机**：Serial1 使用 GPIO47，115200 8N1。每帧 32 字节，帧头 0x20 0x40，28 字节通道数据，末尾 2 字节为前 30 字节累加和。解析 14 路通道，CH1 控制横移，CH2 控制前进，CH4 控制旋转，CH5 控制速度比例，CH6 控制舵机角度。超过 300 ms 无有效帧立即停车。
- **双向串口命令**：在原生 USB-CDC 的 Serial 上增加按行解析的 ASCII 命令，支持 HELP、STATUS、CMD、SERVO、STOP、IBUS、PING、VER。CMD 为 `CMD x y r [s]`，单次指令 500 ms 后自动停车。
- **控制优先级**：网页在最近 300 ms 内持续轮询时网页优先，网页停止轮询后由在线的 iBUS 接收机接管。串口 CMD 用于网页关闭且接收机无信号时的台架测试。
- **其他修复**：`parseIntArg` 改用 `errno == ERANGE` 判断溢出，引脚校验排除了 GPIO0、3、19、20、45、46。

### 4.5 电脑端串口演示脚本

`tools/serial_demo.py` 使用 pyserial 连接原生 USB-CDC 串口，依次发送 PING、STATUS、HELP、SERVO 60、SERVO 90、IBUS、STOP 和 STATUS 并打印返回内容。安装依赖并运行：

```bash
pip install pyserial
python tools/serial_demo.py COM8
python tools/serial_demo.py COM8 --drive
```

`--drive` 会额外发送 `CMD 0 0.3 0 0.4`，让电机运行约 500 ms 后由看门狗自动停车。运行前必须架空四轮，并把 COM8 换成原生 USB 口对应的实际端口号。

## 5. 编译与烧录

### 5.1 本机现有环境（已装好，可直接用）

| 项 | 路径 / 值 |
|---|---|
| arduino-cli | `D:\APP\workbuddy\2026-10-07-20-09-59\esp32_burn\arduino-cli.exe`（v1.6.0） |
| core 数据目录 | `D:\APP\workbuddy\2026-10-07-20-09-59\esp32_burn\arduino_data`（已装 `esp32:esp32@3.3.13`） |
| 当前板子串口 | COM7（CH343 USB 转串口，VID_1A86 / PID_55D3） |
| 编译缓存 | `esp32_burn\wheel_v2\build`（二次编译约 30 秒） |

### 5.2 编译

```bash
cd /d/APP/workbuddy/2026-10-07-20-09-59/esp32_burn
export ARDUINO_DIRECTORIES_DATA="D:/APP/workbuddy/2026-10-07-20-09-59/esp32_burn/arduino_data"

./arduino-cli.exe compile \
  -b "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=cdc,USBMode=hwcdc" \
  --output-dir ./out_v2 ./wheel_v2
```

### 5.3 烧录

```bash
./arduino-cli.exe upload \
  -b "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=cdc,USBMode=hwcdc" \
  -p COM7 --input-dir ./out_v2 ./wheel_v2
```

- 编译参数必须和上面一致（16MB Flash / OPI PSRAM / 3MB APP + 9MB FATFS / USB CDC 开启），否则可能无法启动或 USB 串口异常。
- 预编译产物 `prebuilt/wheel_v2.ino.bin` 为应用镜像，位于 Flash `0x10000`，可配合 esptool 烧写；最稳妥仍是直接用上面的 `arduino-cli upload` 整包烧录。
- wheel_v3 使用相同板型参数，把命令中的 `./wheel_v2` 与 `./out_v2` 换成 `./wheel_v3` 与 `./out_v3` 即可。2026-12-18 编译结果为应用 977,982 字节，全局变量 47,936 字节（14%），零警告，预编译镜像为 `prebuilt/wheel_v3.ino.bin`。

### 5.4 串口日志注意

`CDCOnBoot=cdc` 下 `Serial` 走**原生 USB（USB-CDC）**，而 CH343 口只是 UART。所以：

- 插 **CH343 口（COM7）**：能烧录，但**看不到** `Motor init: FL=OK FR=OK...` 等启动日志（只会有 ROM 启动信息）；
- 想看日志：把线插到板子**另一个 Type-C（原生 USB）口**，会新枚举一个 COM 口，115200 波特率即可看到启动日志。

## 6. 当前状态与已知问题（交接重点）

### 6.1 已完成

- 2026-12-16：`wheel_v2` 在 ESP32 Arduino Core 3.3.13 下编译通过，**零错误零警告**，958,738 B（Flash 30%），RAM 47,512 B（14%）。
- 2026-12-17：经 COM7 烧录到当前 ESP32-S3，958,880 B，9.5 s，Hash 校验通过；回读 Flash `0x10000` 固件头与本地 bin 逐字节一致。
- 2026-12-17 晚：完成实车联调，队伍确认底盘可以正常移动，此前硬件故障已经排除。
- 2026-12-18：`wheel_v3` 编译通过，应用 977,982 B，全局变量 47,936 B（14%），零警告，新增 iBUS 与双向串口功能。
- v2 相对 v1 的改进：停止逻辑（短接刹车/滑行可选）、8 路 LEDC 显式通道 + 失败检测、引脚表校验、`/cmd`/`/servo` 严格参数解析、看门狗只执行一次、舵机滑杆 40ms 节流实时跟随（修复原版拖动时永远不发送的 bug）、`/status` 增加 `motor_ready`。

### 6.2 实车验证与安全提醒

2026-12-15 曾出现两块 ESP32-S3 损坏和至少一块 TB6612 无输出的问题。2026-12-17 晚完成排查与实车联调，队伍确认车辆已经可以正常移动，故障已经排除。

后续接线和调试仍遵守以下原则：

1. 接线前先量电池转接线极性，红对黑应为 +11.1 至 +12.6 V；确认 TB 的 VM 与 VCC 不导通、VCC 与 GND 不短路。
2. 任何可疑的 TB6612 模块，在接新 ESP32 之前先隔离或更换，避免 12 V 经损坏模块倒灌进 3.3 V 轨。
3. 只插 USB、不接电池时，TB 的 VCC、STBY、PWMA、PWMB 应为 3.3 V，VM 应为 0 V。
4. 修改接线或烧录新固件后先架空四轮，把速度条降到 20% 至 30%，再逐项确认前进、后退、横移、旋转和急停。
5. 调试时避免车轮卡死，TB6612 单通道持续电流约 1.2 A，建议安装散热片。

### 6.3 代码待办（评审意见，建议下一位接手后先处理）

1. **默认速度太高且没有斜坡**：v1 默认 35%、`MAX_DUTY=150`（59%）、有 `rampWheels()`；v2 默认 `speedScale=1.00`、网页默认 100%、斜坡整段删除。第一次推杆会从刹车直接跳到满占空比，建议默认降到 40–50%，并在 `loop()` 里恢复限斜率（每 20ms 做一次 slew）。**临时办法：测试前手动把网页轮速条拉到 20–30%。**
2. **横移方向符号翻转**：v2 相对 v1 把 `targetRight` 的符号反了（v1 中 x>0 左移，v2 中 x>0 右移）。v2 形式与标准 X 布局公式一致，但**必须实车确认**；若方向相反，只统一翻转 `applyMix()` 里 `targetRight` 的符号，**不要动 `INVERT` 标志**（会把前进一起反掉）。
3. **诊断时的电平陷阱**：`STOP_USE_ACTIVE_BRAKE=true` 时，待机 **IN1/IN2 都是 3.3V、AO1/AO2 都是 0V**（README 原版已注明）。不能把"AO 恒 0"直接判为 TB 损坏。正确判法：推着摇杆，万用表**跨接 AO1–AO2 量差分**——满速正转 ≈ +VM、反转 ≈ −VM、刹车/滑行 ≈ 0。
4. **wheel_v3 尚未上车验证**：iBUS 对频、通道方向、CH5 速度档位、CH6 舵机行程和串口命令还没有实车记录。首次联调应保持四轮架空，网页关闭后再测试遥控器，接收机断电后确认 300 ms 自动停车。
5. **小瑕疵**：`SERVO_PWM_FREQ`、`SERVO_PWM_RES` 已被 MCPWM 方案弃用但仍残留，可顺手清理。`parseIntArg()` 溢出判断和引脚黑名单已经在 wheel_v3 中修复。

### 6.4 后续路线

- 将 wheel_v3 烧录上车，先架空轮子、速度 20–30% 确认横移符号，再测试 iBUS 对频、通道映射和串口命令，并录制展示视频。
- 独立车载摄像头/图传是另一条链路（模拟 FPV 方案），不在此固件内，不要指望 ESP32 传视频。
- 预留但未做：编码器闭环（GPIO8–13、1/2，5V 编码器需 74LVC245）、升级为金属齿舵机 / 独立 BEC。

## 7. Git 版本管理

- 远端仓库：<https://github.com/NatsuKaze08-10/mecanum-car-firmware>
- 默认分支：`main`，当前共 9 个提交，已与 `origin/main` 同步
- 历史功能分支：`feature/wheel-safety`（已合并到 `main` 并推送到远端）
- 里程碑标签：`v1.0-midterm`（旧版 5 个提交的历史存档）
- 本次提交：在旧版 5 个提交后加入 `wheel_v2`、`wheel_v3`、`serial_demo.py` 及配套文档/镜像，并补充仓库地址说明
- 旧版工程目录与 `.git` 历史完整保留，可用 `git log --all --graph --decorate --oneline` 查看
- `prebuilt/*.bin` 作为中期提交的预编译镜像显式纳入版本管理；其余 Arduino/PlatformIO 编译产物仍由 `.gitignore` 忽略

```bash
git clone https://github.com/NatsuKaze08-10/mecanum-car-firmware.git
```

## 8. 交接提醒与旧版归档

- 实体车、SolidWorks 模型、摄像图传资料不在本仓库内，仅交接电控固件。
- 烧录前确认串口号（本机上次为 **COM7 / CH343**；蓝牙串口 COM3/COM4 别选错）。
- 旧版目录 `wheel_web_remote/`、`wheel_ao_complementary/`、`wheel_web_remote_serial_debug/`、`arm_web_remote/`、`serial_motor_test/` 保留了 2026-12-14 至 2026-12-17 的原始工程，可通过 `git log`、`git show` 或 `git checkout v1.0-midterm` 查看。
