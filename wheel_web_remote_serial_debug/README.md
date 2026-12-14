# 网页遥控 + 串口反馈版

这个版本保留手机网页遥控，同时把 ESP32-S3 收到的命令和四轮输出打印到电脑串口。

## 烧录

用 Arduino IDE 打开：

```text
wheel_web_remote_serial_debug.ino
```

开发板设置：

- Board：ESP32S3 Dev Module
- USB CDC On Boot：Enabled
- USB Mode：Hardware CDC and JTAG
- Flash Size：16MB
- PSRAM：OPI PSRAM
- Upload Speed：921600 或 460800

## 使用

1. ESP32-S3 用 USB 连电脑，烧录。
2. Arduino IDE 打开串口监视器，波特率 `115200`。
3. 手机连接 Wi-Fi：

```text
SSID：MecanumCar
密码：12345678
```

4. 手机浏览器打开：

```text
http://192.168.4.1
```

5. 手机拖动摇杆时，电脑串口会持续打印。

## 串口输出含义

正常上电：

```text
4WD mecanum Wi-Fi web remote
Wi-Fi SSID: MecanumCar
Wi-Fi password: 12345678
Open: http://192.168.4.1
SERIAL DEBUG READY
Pins: FL PWM=4 IN1=5 IN2=6
```

手机前进时：

```text
CMD x=0.00 y=0.80 r=0.00 | age=0ms
MIX x=0.00 y=0.80 r=0.00 | FL=0.80 FR=0.80 RL=0.80 RR=0.80 | PWM=120,120,120,120
```

- `CMD`：ESP32 收到了手机命令
- `MIX`：四轮目标速度和 PWM
- `FAILSAFE STOP`：500ms 没收到命令，自动停车
- `STOP command received`：收到网页停止命令

## 判断方法

| 串口现象 | 结论 |
|---|---|
| 没有启动信息 | 串口端口或 USB CDC 配置问题 |
| 有启动信息，但摇杆时没有 `CMD` | 手机网页命令没有到 ESP32 |
| 有 `CMD`，没有 `MIX` | 程序执行异常 |
| 有 `MIX`，轮子不转 | 查 TB6612 VM、VCC、STBY、共地和电机线 |

`MIX` 只能证明 ESP32 已经计算出 PWM，不能证明 TB6612 的 VM 有电压。电机电源仍需万用表测。

## 重要

- 第一次测试必须架空四轮。
- 只接 Type-C 时，TB6612 的 VM 没有电池供电，电机不会转。
- 要让电机转，必须给 TB6612 的 VM 接电池。
- 不要让 Type-C 的 5V 和降压模块的 5V 同时接 ESP32。
