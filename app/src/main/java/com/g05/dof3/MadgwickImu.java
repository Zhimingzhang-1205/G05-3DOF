package com.g05.dof3;

/**
 * Madgwick IMU AHRS — 公版 3DOF 姿态解算（加速度计 + 陀螺仪）
 *
 * 参考：Madgwick, S.O.H. (2010) "An efficient orientation filter for IMU and MARG sensor arrays"
 * C 实现：https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/
 *
 * 原理：
 *   - 陀螺仪积分 = 主姿态更新（高速）
 *   - 加速度计 = 梯度下降每帧修正（用重力方向约束 roll/pitch）
 *   - 单参数 beta 控制修正强度，无静止检测/偏置跟踪/阈值
 *   - 四元数：Hamilton 约定，表示 sensor→earth 旋转
 */
public class MadgwickImu {

    // ── 四元数（sensor 到 earth 旋转） ──
    private float qw = 1.0f, qx = 0, qy = 0, qz = 0;

    // ── 陀螺仪偏置（梯度下降隐式估计，持续修正） ──
    private float biasX = 0, biasY = 0, biasZ = 0;

    // ── 参数 ──
    private float beta;           // 梯度下降步长（典型 0.033 for 200Hz）
    private float gyroTrust;      // 陀螺仪偏置信任度：越高越快修偏置（默认 0.01）

    private long lastTimestampNs;
    private boolean initialized = false;
    public float deltaMs;

    public MadgwickImu() {
        this(0.033f, 0.01f); // beta=0.033 适合 ±1000dps ICM42688P @200Hz
    }

    /**
     * @param beta 梯度下降步长（0.01~0.1，越小越平滑越大收敛越快）
     * @param gyroTrust 偏置学习率（0.001~0.05）
     */
    public MadgwickImu(float beta, float gyroTrust) {
        this.beta = beta;
        this.gyroTrust = gyroTrust;
    }

    /** 重置四元数为恒等，偏置归零 */
    public void reset() {
        qw = 1.0f; qx = 0; qy = 0; qz = 0;
        biasX = 0; biasY = 0; biasZ = 0;
        initialized = false;
    }

    public void setBias(float bx, float by, float bz) {
        this.biasX = bx; this.biasY = by; this.biasZ = bz;
    }

    public void setBeta(float b) { this.beta = b; }
    public float[] getBias() { return new float[]{biasX, biasY, biasZ}; }

    /**
     * 用加速度计初始化姿态（重力对齐）
     * @param ax, ay, az 归一化加速度（重力方向）
     */
    public void initFromGravity(float ax, float ay, float az) {
        // 假设加速度向量为 [ax, ay, az]（归一化），重力指向 +Z 世界坐标系
        // 从重力方向旋转到 [0, 0, 1] 的最短四元数
        float len = (float)Math.sqrt(ax*ax + ay*ay + az*az);
        if (len < 0.001f) return;
        ax /= len; ay /= len; az /= len;

        // 旋转轴 = gravity × world_up（[0,0,1]），旋转角 = acos(gravity·world_up)
        // 最简：q = [cos(θ/2), ...] where θ/2 从 dot 计算
        if (az >= 0.999f) {
            qw = 1.0f; qx = 0; qy = 0; qz = 0; // 已经对准
            return;
        }
        if (az <= -0.999f) {
            // 倒置：绕任意水平轴 180°
            qw = 0; qx = 1; qy = 0; qz = 0;
            return;
        }
        // 一般情况：绕 [gravity × up] 旋转
        float rx = -ay;  // cross(gravity, [0,0,1]) = [gy*1 - 1*0, 1*0 - gx*1, gx*0 - gy*0] = [ay, -ax, 0]
        float ry = ax;   // 但 cross([ax,ay,az], [0,0,1]) = [ay, -ax, 0]
        // 归一化旋转轴
        float rLen = (float)Math.sqrt(rx*rx + ry*ry);
        if (rLen < 0.0001f) { qw = 1; qx = 0; qy = 0; qz = 0; return; }
        rx /= rLen; ry /= rLen;
        float halfAng = (float)(Math.acos(az) * 0.5);  // az = dot(gravity, up) = cos(θ)
        float s = (float)Math.sin(halfAng);
        qw = (float)Math.cos(halfAng);
        qx = rx * s;
        qy = ry * s;
        qz = 0;
    }

    /**
     * 主更新
     * @param timestampNs 纳秒时间戳
     * @param ax, ay, az 加速度 (m/s²)，已做六面校准 + 轴映射
     * @param gx, gy, gz 陀螺仪 (rad/s)，已做六面校准 + 轴映射
     */
    public void update(long timestampNs,
                       float ax, float ay, float az,
                       float gx, float gy, float gz) {

        if (!initialized) {
            initialized = true;
            lastTimestampNs = timestampNs;
            return;
        }

        // ── dt ──
        long diff = timestampNs - lastTimestampNs;
        if (diff <= 0) diff = 1;
        float dt = diff / 1_000_000_000.0f;
        deltaMs = dt * 1000.0f;
        lastTimestampNs = timestampNs;

        // ── 陀螺仪去偏置 ──
        float gxB = gx - biasX;
        float gyB = gy - biasY;
        float gzB = gz - biasZ;

        // ── 陀螺仪积分：qDot = 0.5 * q ⊗ [0, gx, gy, gz] ──
        float qDotW = 0.5f * (-qx * gxB - qy * gyB - qz * gzB);
        float qDotX = 0.5f * ( qw * gxB + qy * gzB - qz * gyB);
        float qDotY = 0.5f * ( qw * gyB - qx * gzB + qz * gxB);
        float qDotZ = 0.5f * ( qw * gzB + qx * gyB - qy * gxB);

        // ── 加速度计修正（梯度下降） ──
        float accLen = (float)Math.sqrt(ax*ax + ay*ay + az*az);
        if (accLen > 0.01f) { // 忽略零加速度
            float invLen = 1.0f / accLen;
            float nax = ax * invLen, nay = ay * invLen, naz = az * invLen;

            // 辅助变量
            float _2qw = 2.0f * qw, _2qx = 2.0f * qx, _2qy = 2.0f * qy, _2qz = 2.0f * qz;
            float _4qw = 4.0f * qw, _4qx = 4.0f * qx, _4qy = 4.0f * qy;
            float _8qx = 8.0f * qx, _8qy = 8.0f * qy;
            float qw2 = qw * qw, qx2 = qx * qx, qy2 = qy * qy, qz2 = qz * qz;

            // 梯度 f = [df/dqw, df/dqx, df/dqy, df/dqz]
            // 代价函数 F(q) 在 Madgwick 原始公式基础上调整符号（重力=[0,0,1]）
            float s0 = _4qw * qy2 + _2qy * nax + _4qw * qx2 - _2qx * nay;
            float s1 = _4qx * qz2 - _2qz * nax + 4.0f * qw2 * qx - _2qw * nay - _4qx + _8qx * qx2 + _8qx * qy2 + _4qx * naz;
            float s2 = 4.0f * qw2 * qy + _2qw * nax + _4qy * qz2 - _2qz * nay - _4qy + _8qy * qx2 + _8qy * qy2 + _4qy * naz;
            float s3 = 4.0f * qx2 * qz - _2qx * nax + 4.0f * qy2 * qz - _2qy * nay;

            // 归一化梯度
            float sLen = (float)Math.sqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3);
            if (sLen > 0.0001f) {
                s0 /= sLen; s1 /= sLen; s2 /= sLen; s3 /= sLen;

                // 梯度下降修正（减去梯度方向）
                qDotW -= beta * s0;
                qDotX -= beta * s1;
                qDotY -= beta * s2;
                qDotZ -= beta * s3;

                // 偏置估计：偏置变化 ≈ 2 * beta * s_vec（梯度方向反映偏置误差）
                biasX += gyroTrust * 2.0f * beta * s1;
                biasY += gyroTrust * 2.0f * beta * s2;
                biasZ += gyroTrust * 2.0f * beta * s3;
            }
        }

        // ── 积分 ──
        qw += qDotW * dt;
        qx += qDotX * dt;
        qy += qDotY * dt;
        qz += qDotZ * dt;

        // ── 归一化 ──
        float norm = (float)Math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
        if (norm > 0.0001f) {
            norm = 1.0f / norm;
            qw *= norm; qx *= norm; qy *= norm; qz *= norm;
        }
    }

    // ── 查询 ──
    public float[] getQuaternion() { return new float[]{qw, qx, qy, qz}; }

    public float[] getEulerAnglesDeg() {
        float r20 = 2.0f * (qx * qz - qw * qy);
        float r21 = 2.0f * (qy * qz + qw * qx);
        float r22 = 1.0f - 2.0f * (qx * qx + qy * qy);
        float r10 = 2.0f * (qx * qy + qw * qz);
        float r00 = 1.0f - 2.0f * (qy * qy + qz * qz);
        float roll  = (float)Math.atan2(r21, r22) * 57.29578f;
        float pitch = (float)Math.asin(Math.max(-1.0f, Math.min(1.0f, -r20))) * 57.29578f;
        float yaw   = (float)Math.atan2(r10, r00) * 57.29578f;
        return new float[]{roll, pitch, yaw};
    }

    /** 已弃用（兼容旧接口） */
    public boolean isCalibrated() { return true; }
    public int getCalibrationProgress() { return 100; }
    public void setAutoCalibrate(boolean v) {}
    public void adjustYawBias(float c) { biasX -= c * 0.05f; }
}
