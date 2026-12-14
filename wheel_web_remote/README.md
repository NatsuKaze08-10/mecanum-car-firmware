# Arduino IDE 版网页遥控

> **当前版本：中期考核无编码器版。** 四个电机按普通两线 JGB37-520 使用，网页轮速是开环 PWM；编码器 A/B、74LVC245、RPM 和 PI 闭环暂不接，考核后再升级。

## 环境

- Arduino IDE 2.x
- ESP32 Arduino Core **3.x**
- 开发板：ESP32S3 Dev Module

## 安装 ESP32 支持

Arduino IDE：

1. 打开 `文件 → 首选项`。
2. 在“附加开发板管理器网址”中加入：

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

3. 打开 `工具 → 开发板 → 开发板管理器`。
4. 搜索 `esp32`，安装 **esp32 by Espressif Systems 3.x**。

## 打开工程

打开：

```text
wheel_web_remote.ino
```

Arduino IDE 要求 `.ino` 文件所在文件夹名与文件名一致，本目录已经处理好。

## 开发板设置

- Board：`ESP32S3 Dev Module`
- Flash Size：`16MB Flash`
- PSRAM：`OPI PSRAM`
- Partition Scheme：`16MB Flash (3MB APP/9.9MB FATFS)` 或默认 16MB 方案
- USB CDC On Boot：`Enabled`
- USB Mode：`Hardware CDC and JTAG`
- Upload Speed：`921600` 或 `460800`
- Port：选择 ESP32-S3 对应串口

如果上传失败，按住 BOOT，按一下 RESET，松开 BOOT，再重新上传。

## 使用

1. 烧录完成。
2. 手机连接 Wi-Fi：

```text
SSID：MecanumCar
密码：12345678
```

3. 浏览器打开：

```text
http://192.168.4.1
```

4. 先架空四轮测试。

## 代码位置

主文件：

```text
wheel_web_remote.ino
```

网页、Wi-Fi、电机控制都在这个文件里。

## 重要

- 代码使用 ESP32 Arduino Core 3.x 的 `ledcAttach()`。
- 如果安装的是 ESP32 Core 2.x，需要改成 `ledcSetup()` + `ledcAttachPin()`。
- `MAX_DUTY` 默认 150，第一次测试不要直接改到 255。
- 轮子方向反时修改对应的 `FL_INVERT`、`FR_INVERT`、`RL_INVERT`、`RR_INVERT`。

## 35KG 舵机

新增舵机信号引脚：**GPIO14**。

```text
舵机信号（橙/黄/白） -> GPIO14
舵机电源正极（红）   -> 独立 6V 5A BEC
舵机电源负极（棕/黑） -> 公共 GND
```

舵机不要从 ESP32 的 3.3V/5V 取电。舵机 BEC、ESP32、TB6612、电池必须共地，舵机电源端建议并 1000uF 电容。

网页支持：

- 转台角度滑杆：10°–170°
- ±5° 微调
- 轮速滑杆：20%–100%
- 横屏游戏式布局
- 全屏按钮

详细接线见 `02_装配调试/舵机接线与控制说明.md`。

