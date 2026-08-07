# ICM-42688 IMU 数据读取文档

> 项目：G05-3DOF（基于 SmartGlassesProject G05 分支）
> 模块：`app/src/main/java/com/g05/dof3/IMUManager.java`
> 更新：2026-08-07

---

## 1. 概述

ICM-42688-P 是 TDK InvenSense 的高精度 6 轴惯性传感器（3 轴加速度计 + 3 轴陀螺仪），
通过 I2C/SPI 与 SoC 通信。在智能眼镜平台上，**驱动层（内核/厂商 HAL）负责寄存器配置，
应用层直接读取 Linux input 子系统上报的数据**，无需（也不能）直接操作 I2C 寄存器。

**读取链路：**

```
ICM-42688P ──I2C/SPI──> 内核驱动 ──input 子系统──> /dev/input/eventX
                                                          │
                                            应用层 FileInputStream 读取
                                            解析 input_event 结构体
                                                          │
                                              加速度/陀螺仪原始值 ──> 物理量换算
```

---

## 2. 设备发现

传感器在 Linux input 子系统中的设备名固定为 `icm42688p-input`。

### 2.1 设备路径查找（findInputDevice）

```java
private static final String INPUT_NAME = "icm42688p-input";

// 1) 遍历 /sys/class/input/input*/name，匹配 "icm42688p-input"
//    → /dev/input/eventN（N 与 inputN 对应）
// 2) 备用：直接试探常见路径 /dev/input/event2 ~ event4
// 3) 兜底：返回 /dev/input/event2
```

**注意**：`/sys/class/input/inputN/name` 与 `/dev/input/eventN` 的编号**一一对应**
（input5 → event5）。不同眼镜主板（Coray Air / Exumu Lite）设备号可能不同，必须动态查找。

---

## 3. 传感器唤醒

ICM-42688P 默认可能处于低功耗/休眠状态，需要先写入 misc 设备唤醒。

```java
// /dev/icm42688p_misc: 写 '1' 唤醒，写 '0' 休眠
Process p = Runtime.getRuntime().exec(
    new String[]{"su", "-c", "echo 1 > /dev/icm42688p_misc"});
```

**关键点**：
- 优先走 `su`（部分系统 /dev 写权限受限）；失败则直接 `FileOutputStream` 写
- `startReading()` 前调用 `enableImuDevice()`，`stopReading()` 后调用 `disableImuDevice()`
- 唤醒后驱动才会开始上报 input 事件

---

## 4. 数据读取与解析

### 4.1 读取线程

```java
readThread = new Thread(() -> {
    FileInputStream fis = new FileInputStream(inputDevicePath);
    byte[] buffer = new byte[24];
    int offset = 0;
    while (isRunning) {
        bytesRead = fis.read(buffer, offset, 24 - offset);
        offset += bytesRead;
        if (offset == 24) { parseInputEvent(buffer); offset = 0; }
    }
});
readThread.setPriority(Thread.MAX_PRIORITY);  // 高优先级保证实时性
```

- 每次精确读 **24 字节**（一个 `input_event` 结构体大小）
- 处理部分读/粘包：`offset` 累积，凑满 24 字节才解析

### 4.2 input_event 结构体（24 字节，小端）

```c
struct input_event {
    struct timeval time;   // 16 字节: tv_sec(8) + tv_usec(8)  内核时间戳
    __u16 type;            // 2 字节: 事件类型
    __u16 code;            // 2 字节: 事件编码（轴号）
    __s32 value;           // 4 字节: 原始值（有符号）
};
```

### 4.3 事件类型与轴映射（EV_ABS = 0x03）

| code | 含义 | 轴 |
|------|------|-----|
| 0x00 | 加速度 X | Accel X |
| 0x01 | 加速度 Y | Accel Y |
| 0x02 | 加速度 Z | Accel Z |
| 0x03 | 陀螺仪 X | Gyro X |
| 0x04 | 陀螺仪 Y | Gyro Y |
| 0x05 | 陀螺仪 Z | Gyro Z |

驱动按 **X → Y → Z** 顺序分别上报，应用层缓存各轴，**收到 Z 轴（code=0x02 或 0x05）
时拼成一组完整 6 轴数据**再回调。

### 4.4 时间戳

- `tv_sec`：秒（8 字节小端）
- `tv_usec`：微秒（8 字节小端）
- 用于计算相邻数据帧间隔 dt（姿态解算积分用）

---

## 5. 量程与换算系数

> 驱动当前配置：**Accel ±4g，Gyro ±1000dps**（与寄存器出厂默认不同，厂商 HAL 已设定）

### 5.1 加速度：raw → m/s²

```java
// ±4g 量程：满量程 32768 LSB = 4g
// 1g = 9.80665 m/s²，所以 32768 LSB = 4 × 9.80665 m/s²
// 1 LSB = 4 × 9.80665 / 32768 = 9.80665 / 8192
private static final float ACCEL_SCALE = 9.80665f / 8192.0f;

float accX = rawAccX * ACCEL_SCALE;   // m/s²
```

### 5.2 陀螺仪：raw → rad/s（含实机标定修正）

```java
// ±1000dps 量程：32768 LSB = 1000dps → 1 LSB = 1000/32768 = 0.0305176 dps
// 转弧度：× π/180 = 0.0174533
// → 基准系数 = 0.0174533 / 32.768
//
// ⚠️ 实机标定修正：整机旋转 360°，IMU 积分累积约 372°（误差 +12°）
//    即传感器灵敏度偏高 → 乘修正系数 360/372
private static final float GYRO_SCALE = 0.01745329252f / 32.768f * 360f / 372f;

float gyroX = rawGyroX * GYRO_SCALE;   // rad/s
```

| 参数 | 值 | 说明 |
|------|-----|------|
| Accel 量程 | ±4g | 8192 LSB/g |
| Gyro 量程 | ±1000dps | 32.768 LSB/dps |
| GYRO_SCALE | ≈0.0005167 rad/s/LSB | 含 360/372 标定修正 |

---

## 6. 数据回调接口

```java
public interface IMUListener {
    void onImuData(long sec, long usec,                    // 内核时间戳
                   float accX, float accY, float accZ,     // m/s²
                   float gyroX, float gyroY, float gyroZ,  // rad/s
                   int rawAccX, int rawAccY, int rawAccZ,  // 原始值
                   int rawGyroX, int rawGyroY, int rawGyroZ);
    void onError(String error);
}
```

- 原始值和物理量都回调，方便上层调试/标定
- `BATCH_SIZE = 1`：每个完整 6 轴帧立即回调（无批量）

---

## 7. 与上层姿态解算的衔接（Imu3Dof）

```
IMUManager.onImuData ──> Imu3Dof.update(...)
                            │
                            ├─ 自动校准（启动 ~20s，静止采样求均值 → 零偏 bias）
                            ├─ 去偏置 biasX/biasY/biasZ
                            ├─ 低通滤波（FILTER_ALPHA=0.2）
                            ├─ 死区（GYRO_DEADBAND=0.015 rad/s）
                            └─ 姿态积分（四元数）+ 重力修正（BETA=1.0）
```

### 自动校准参数（2026-08-07 更新）

| 参数 | 值 | 说明 |
|------|-----|------|
| CALIBRATION_SAMPLES | 2000 | 约 20s @ 100Hz |
| 采样静止阈值 | gMag < 1.0 | 约 57°/s，容忍高零偏眼镜 |
| 运动中断 | 样本清零重来 | 避免混合运动数据 |
| 兜底 | 5s 无样本强制完成 | 防止卡 0% |

---

## 8. 常见问题排查

| 现象 | 可能原因 | 处理 |
|------|---------|------|
| 读不到数据 | 设备未唤醒 | 检查 `echo 1 > /dev/icm42688p_misc` 是否成功 |
| | 设备路径不对 | 确认 `findInputDevice()` 找到真实 eventX |
| | su 权限失败 | 换直接 FileOutputStream 写 |
| 读数全 0 | 传感器休眠/驱动未加载 | dmesg 查驱动加载 |
| 自动校准卡 0% | 静态零偏超过采样阈值 | 阈值已放宽至 1.0 + 5s 兜底 |
| 积分漂移 | 零偏未校准准 | 静置启动，让自动校准完成 |
| 角度误差固定比例 | GYRO_SCALE 未标定 | 实机 360° 旋转验证，调整 360/372 |

---

## 9. 相关文件

- `app/src/main/java/com/g05/dof3/IMUManager.java` — 本文档主体（读取 + 解析 + 换算）
- `app/src/main/java/com/g05/dof3/Imu3Dof.java` — 姿态解算（消费 IMU 数据）
- `app/src/main/java/com/g05/dof3/IMUCalibration.java` — 六面加速度计校准
- `app/src/main/java/com/g05/dof3/MainActivity.java` — 主流程（启动/停止读取）
- 参考：`~/S09-MT/IMU-APP/` — 同源 IMU 读取 Demo
