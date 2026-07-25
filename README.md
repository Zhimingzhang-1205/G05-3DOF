# G05-3DOF

基于 SmartGlassesProject G05 分支的 **3DOF 姿态解算 Demo**。

## 概述

通过 ICM42688P IMU 传感器读取高精度加速度计和陀螺仪数据，
使用 **Madgwick AHRS 滤波算法** 实时解算眼镜的 3DOF 位姿
（Roll / Pitch / Yaw），并实现"固定正前方"参考点效果。

## 功能

- ✅ 从 `/dev/icm42688p_misc` 读取 ICM42688P IMU 数据
- ✅ Madgwick 六轴姿态融合（加速度计 + 陀螺仪）
- ✅ 陀螺仪零偏自动校准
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
│           ├── MadgwickAHRS.java      -- 姿态融合滤波器
│           └── PoseCanvasView.java    -- 可视化画布
├── build.gradle
├── settings.gradle
└── gradlew
```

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
3. 等待 **陀螺仪自动校准完成**（~100 帧，约 0.5 秒）
4. 面向正前方，点击 **[校准正前方]** 记录参考方向
5. 转动眼镜，观察屏幕上的 **红色瞄准点**——始终指向正前方
6. 点击 **[重置姿态]** 清除校准和偏置

## 姿态解算算法

### Madgwick AHRS (6轴)

- **陀螺仪积分**提供高速姿态跟踪
- **加速度计**通过重力向量修正 Roll/Pitch 漂移
- **梯度下降法**融合两者，计算最优四元数
- 参数 `β` 控制融合权重（当前 0.1，抗漂移优先）
- 无磁力计，Yaw 角会缓慢漂移，属正常现象

## 依赖

- Android 9.0+ (API 28+)
- 设备 Root 权限（访问 `/dev/icm42688p_misc`）
- 硬件层需要 ICM42688P 传感器 + input 驱动
