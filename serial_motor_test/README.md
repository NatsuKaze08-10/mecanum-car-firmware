# 串口单电机测试

## 文件

```text
serial_motor_test.ino
```

## Arduino IDE 设置

- 开发板：ESP32S3 Dev Module
- 波特率：115200
- USB CDC On Boot：Enabled
- Flash Size：16MB
- PSRAM：OPI PSRAM

## 接线

```text
GPIO4  -> TB6612 #1 PWMA
GPIO5  -> TB6612 #1 AIN1
GPIO6  -> TB6612 #1 AIN2
AO1/AO2 -> 左前电机

ESP32-S3 3.3V -> TB6612 VCC
ESP32-S3 3.3V -> TB6612 STBY
ESP32-S3 GND  -> 公共 GND
电池正极 -> 保险丝 -> 开关 -> TB6612 VM
电池负极 -> 公共 GND
```

## 串口命令

| 命令 | 功能 |
|---|---|
| `f` | 持续正转 |
| `b` | 持续反转 |
| `s` | 停止 |
| `t` | 正转 2 秒后自动停止 |
| `+` | PWM 占空比增加 20 |
| `-` | PWM 占空比减少 20 |
| `d` | 打印当前方向、占空比、AIN1/AIN2 状态 |
| `h` | 显示帮助 |

## 只接 Type-C 时

可以测：

- GPIO5/AIN1 电压
- GPIO6/AIN2 电压
- GPIO4/PWMA 平均电压
- TB6612 VCC 和 STBY 电压
- 共地是否正常

不能测：

- TB6612 VM 电压
- AO1/AO2 输出
- 电机是否转动

要测 AO1/AO2 和电机，必须给 TB6612 VM 接电池。

## 万用表预期

发送 `f` 后：

- AIN1：3.3V
- AIN2：0V
- PWMA：有跳动电压

发送 `b` 后：

- AIN1：0V
- AIN2：3.3V
- PWMA：有跳动电压

发送 `s` 后：

- AIN1：0V
- AIN2：0V
- PWMA：0V

## 安全

- 四轮架空。
- PWM 初始为 100/255。
- 最高限制为 150/255。
- 测完发送 `s` 停止。
- Type-C 的 5V 和降压模块的 5V 不要同时接 ESP32。
