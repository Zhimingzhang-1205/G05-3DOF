# G05-3DOF

基于 SmartGlassesProject G05 分支的 **3DOF 姿态解算 Demo**。

## 概述

通过 ICM42688P IMU 传感器读取高精度加速度计和陀螺仪数据，
使用 **Monado 风格条件性重力修正算法** 实时解算眼镜的 3DOF 位姿
（Roll / Pitch / Yaw），并实现"固定正前方"参考点效果。

## 功能

- ✅ 从 `/dev/icm42688p_misc` 读取 ICM42688P IMU 数据
- ✅ **Monado** 六轴姿态融合（陀螺仪积分 + 条件性重力修正）
- ✅ 陀螺仪零偏自动校准（启动时 750ms）
- ✅ 运行时陀螺仪偏置手动重校准
- ✅ 世界空间加速度 FIFO 滤波
- ✅ 自适应修正速率（运动时快、静止时慢）
- ✅ 3DOF 实时可视化 (Roll/Pitch/Yaw)
- ✅ "校准正前方"——固定参考方向，始终指向原位置
- ✅ 人工地平线（天空/地面分离，带 Roll 倾斜补偿）

## 项目结构

```
G05-3DOF/
├── app/
│   ├── build.gradle
│   └── src/main/
│       ├── AndroidManifest.xml
│       └── java/com/g05/dof3/
│           ├── MainActivity.java      -- 主界面 + 控制逻辑
│           ├── IMUManager.java        -- IMU 传感器读取
│           ├── Imu3Dof.java           -- Monado 风格 3DOF 姿态解算
│           └── PoseCanvasView.java    -- 可视化画布
├── build.gradle
├── settings.gradle
└── gradlew
```

## 姿态解算算法

### Monado 风格 `Imu3Dof`（替代 Madgwick）

区别于 Madgwick 的每帧梯度下降法，Monado 采用更保守的策略：

```
每帧:
  1. 陀螺仪积分 → 更新姿态（高速）
  2. 检测是否"稳定"：
     - accel 接近 1g (±0.9)
     - gyro 接近零 (<0.1 rad/s)
  3. 稳定持续 ≥300ms：
     - 从 FIFO 取加速度均值
     - 计算重力方向误差 (tilt)
     - 记录修正轴/角度
  4. 如有待修正量 → 缓慢应用：
     - 运动时：最快 180°/5s (36°/s)
     - 静止时：最慢 180°/60s (3°/s)
     - 实际速率 = 0.5 × gyro_length × max_rate
```

**核心优势：** 只在确信时修正，噪声不会污染姿态，Yaw 漂移速度慢于 Madgwick。

### 陀螺仪偏置

| 阶段 | 方式 | 样本数 |
|------|------|--------|
| 启动 | 自动累积平均 | 150帧 @ 200Hz (0.75s) |
| 运行时 | 手动触发（取 300ms 均值） | ~60 帧 |

## 编译

```bash
cd /Users/zhangzhiming/G05-3DOF
./gradlew assembleDebug
```

## 安装

```bash
# 如果之前安装过其他签名版本
adb uninstall com.g05.dof3

# 安装
adb install app/build/outputs/apk/debug/app-debug.apk
```

## 使用说明

1. **安装**后启动 APP，默认横屏
2. 点击 **[启动]** 打开 IMU 传感器
3. 等待 **陀螺仪自动校准完成**（~0.75 秒，状态显示百分比）
4. 面向正前方，点击 **[校准正前方]** 记录参考方向
5. 转动眼镜，观察屏幕上的 **红色瞄准点**——始终指向正前方
6. 点击 **[重置姿态]** 清除校准和偏置

## 依赖

- Android 9.0+ (API 28+)
- 设备 Root 权限（访问 `/dev/icm42688p_misc`）
- 硬件层需要 ICM42688P 传感器 + input 驱动
