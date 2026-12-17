# 4WD 麦轮网页遥控：AO1/AO2 始终反相安全版

这个工程使用 ESP32-S3 的 **MCPWM 硬件互补输出**，让 TB6612 每个通道的 AO1/AO2 和 BO1/BO2 在前进、后退、平移、旋转以及任意速度下始终反相。

## 安全设置

- 默认轮速：**35%**
- 最高轮速：**100%**（滑杆 20%–100%）
- 100% 且摇杆推满时，输出静态高/低：AO1 常高、AO2 常低，四通道 4 高 4 低
- 其余速度仍是 40kHz 反相 PWM
- PWM 频率：**40kHz**
- 加速斜坡：约 0.67 秒从 0 到满幅
- 减速斜坡：约 0.40 秒从满幅到 0
- 急停/断连：立即回到 50/50 反相，平均输出为 0
- 极低速死区：抑制无意义的高频电流
- 舵机安全范围：10°–170°
- 电池和 USB 不同时供电
- 第一测试必须架空四轮

静态高/低只在 `value >= 0.999` 时出现，而 `value = wheelCurrent × speedScale`，所以必须同时满足：

1. 网页轮速滑杆拉到 **100%**；
2. 摇杆推到最边缘（行程 100%），并保持约 0.67 秒等斜坡爬完。

两项缺一个都会退回 PWM。低速测试时把滑杆留在 20%–40% 即可。
`speedScale` 的上限由下面的常量控制，若改回 `0.80f` 就永远到不了静态档：

```cpp
constexpr float MAX_SPEED_SCALE = 1.00f;
```

## 和旧工程的区别

旧工程：PWMA/PWMB 输出 PWM，IN1/IN2 静态方向，停止时两个输出都低。

新工程：

- **PWMA/PWMB 固定高电平**
- **IN1/IN2 由 MCPWM 输出硬件互补 PWM**
- 四路电机使用 MCPWM group 0 的三个 operator 和 group 1 的一个 operator
- 舵机 GPIO14 使用 MCPWM group 1 的另一个 operator

现有接线不用改：

- PWMA/PWMB 仍接原来的 GPIO4、GPIO17、GPIO7、GPIO38，代码固定输出高电平。
- IN1/IN2 仍接原来的 GPIO5/6、18/21、15/16、39/40，现在由它们输出互补 PWM。
- 舵机信号仍接 GPIO14。

## 输出行为

```text
任意方向、任意速度：IN1/IN2 为 40kHz 硬件互补 PWM
100% 且摇杆推满：强制静态，AO1 常高 / AO2 常低（反向则相反）
停止：IN1/IN2 为 50/50 反相 PWM，平均电压为 0
```

每个瞬间始终满足：

```text
AO1 = !AO2
BO1 = !BO2
```

四个通道合计始终是 **4 个高、4 个低**（按瞬时电平）。

注意：速度低于 100% 时，输出是 40kHz 反相 PWM。万用表会读到互补的平均电压，不能像静态高/低那样判断；要观察瞬时始终反相，需要用示波器或逻辑分析仪。

## 编译和上传

工程已用 Arduino CLI 针对以下配置编译通过：

```text
ESP32S3 Dev Module
Flash Size: 16MB
Partition: 16M Flash (3MB APP/9.9MB FATFS)
PSRAM: OPI PSRAM
USB CDC On Boot: Enabled
Upload Speed: 921600
```

如果 Arduino IDE 因为 Windows 中文用户名缓存路径编译失败，直接双击：

```text
编译并上传.bat
```

默认上传到 `COM5`。如果端口不是 COM5，可以右键编辑批处理，把 `set "PORT=COM5"` 改成实际端口。

批处理使用短编译目录 `C:\mecanum_ao_build`，可以避开 Arduino 默认缓存路径的 assembler 报错。

## 手机网页

手机连接：

```text
SSID：MecanumCar
密码：12345678
地址：http://192.168.4.1
```

网页包含：

- 左侧摇杆：前进、后退、左右平移
- 右侧转台角度滑杆：10°–170°
- 原地旋转按钮
- 轮速滑杆：20%–100%（默认 35%）
- 急停、松手停车、断连 500ms 自动停车

第一次测试必须架空四轮。
