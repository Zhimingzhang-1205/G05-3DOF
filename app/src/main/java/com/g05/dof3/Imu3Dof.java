package com.g05.dof3;

/**
 * Monado 风格的 3DOF 姿态解算器
 *
 * 核心思路（区别于 Madgwick 每帧梯度下降）：
 * - 陀螺仪积分作为主姿态更新（高速响应）
 * - 加速度计修正仅在检测到"设备稳定"时才触发（条件性修正）
 * - 修正速率自适应：运动快→修得快，静止→修得慢
 * - 加速度数据转入世界空间后再滤波，避免重复变换
 * - 陀螺仪偏置：启动时自动校准 + 运行时可手动触发
 *
 * 参考: Monado `src/xrt/auxiliary/math/m_imu_3dof.c`
 */
public class Imu3Dof {

    // ── 状态 ──
    private float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f; // 姿态四元数

    // 上一帧数据
    private long lastTimestampNs;
    private float lastGx, lastGy, lastGz;
    private float lastAx, lastAy, lastAz;

    // ── FIFO 滤波器 ──
    private FifoFilter worldAccelFilter; // 世界空间加速度（用于重力修正）
    private FifoFilter gyroFilter;       // 陀螺仪（用于偏置计算）
    private static final int FIFO_SIZE = 1000;

    // ── 重力修正（Madgwick 风格 + 自适应速率） ──
    private boolean gravEnabled = true;
    // BETA：重力修正增益
    // 不区分动静（去掉自适应倍率，防止正反馈），统一使用温和修正
    // 运动时 accel 偏离 1g 自动跳过，静止时每次修正量小但持续运行
    private static final float BETA = 1.0f;

    // ── 陀螺仪偏置 ──
    private float biasX, biasY, biasZ;

    // ── 防抖：低通滤波 ──
    private float smoothGx, smoothGy, smoothGz;
    private static final float FILTER_ALPHA = 0.2f;   // 适当滤波（~40ms 时间常数）
    private static final float GYRO_DEADBAND = 0.015f; // 死区：低于此值归零

    // ── 运行时偏置跟踪（自适应速率） ──
    private int stationaryCount = 0;
    private static final float STATIC_GYRO_THRESHOLD = 0.12f;  // ~6.9°/s
    private static final int STATIC_FRAMES_NEEDED = 20;         // 0.1s @ 200Hz
    // 偏置适应速率：静止越久，跟踪越快（应对温度漂移）
    private static final float BIAS_ADAPT_RATE_SLOW = 0.02f;   // 0.1s~0.2s
    private static final float BIAS_ADAPT_RATE_MED  = 0.08f;   // 0.2s~0.4s
    private static final float BIAS_ADAPT_RATE_FAST = 0.15f;   // >0.4s
    private static final int STATIONARY_MED_FRAMES  = 40;       // 0.2s @ 200Hz
    private static final int STATIONARY_FAST_FRAMES = 80;      // 0.4s @ 200Hz
    private float biasAdaptRate = BIAS_ADAPT_RATE_SLOW;

    // ── 自动校准 ──
    private boolean autoCalibrate = true;
    private int calibrationCount = 0;
    private float calibSumX, calibSumY, calibSumZ;
    private long lastCalibAttemptNs = 0;   // 兜底计时：连续无有效样本时间
    private static final int CALIBRATION_SAMPLES = 2000; // ~20s @ 100Hz（更准）

    // ── 运行状态 ──
    private boolean initialized = false;  // 是否收到过第一帧
    private boolean gravityAligned = false; // 是否已完成重力对齐
    private int gyroSkipFrames = 0;         // 偏置更新后跳过陀螺仪积分的帧数

    // ── 调试统计 ──
    private float accelLength;
    private float gyroLength;
    private float gyroBiasedLength;
    private float deltaMs;
    private float lastGxB, lastGyB, lastGzB;

    public Imu3Dof() {
        worldAccelFilter = new FifoFilter(FIFO_SIZE);
        gyroFilter = new FifoFilter(FIFO_SIZE);
    }

    /**
     * 从重力矢量初始化姿态（眼镜坐标系与手机不同，必须做重力对齐）
     *
     * @param ax 加速度 X (m/s²) — 取 5~10 帧平均值
     * @param ay 加速度 Y
     * @param az 加速度 Z
     */
    public void initFromGravity(float ax, float ay, float az) {
        float len = (float) Math.sqrt(ax*ax + ay*ay + az*az);
        if (len < 0.001f) return;

        // 归一化重力方向（设备坐标系）
        float gx = ax / len;
        float gy = ay / len;
        float gz = az / len;

        // 目标：设备坐标系的重力方向 → 世界坐标系 (0, 0, 1)（Z+ 向上）
        // 与 gravityCorrection() 中的 Z-up 约定保持一致
        // rotateVector(gx, gy, gz) 应等于 (0, 0, 1)
        // 计算从 (gx,gy,gz) 到 (0,0,1) 的旋转四元数

        float[] from = {gx, gy, gz};
        float[] to = {0, 0, 1};

        float cx = from[1]*to[2] - from[2]*to[1];
        float cy = from[2]*to[0] - from[0]*to[2];
        float cz = from[0]*to[1] - from[1]*to[0];
        float crossLen = (float) Math.sqrt(cx*cx + cy*cy + cz*cz);
        float dot = from[0]*to[0] + from[1]*to[1] + from[2]*to[2];

        if (crossLen > 0.001f) {
            float angle = (float) Math.acos(Math.max(-1.0f, Math.min(1.0f, dot)));
            float halfAngle = angle * 0.5f;
            float sinHalf = (float) Math.sin(halfAngle);
            cx /= crossLen;
            cy /= crossLen;
            cz /= crossLen;
            qw = (float) Math.cos(halfAngle);
            qx = cx * sinHalf;
            qy = cy * sinHalf;
            qz = cz * sinHalf;
        } else if (dot < 0) {
            // 180° 相反方向
            qw = 0; qx = 1; qy = 0; qz = 0;
        }
        // 已对齐 → 保持 identity

        gravityAligned = true;
        initialized = false; // 让下一帧更新走首帧设置，初始化时间戳
    }

    /**
     * 重置所有状态（包括校准）
     */
    public void reset() {
        qw = 1.0f; qx = 0; qy = 0; qz = 0;
        initialized = false;
        gravityAligned = false;
        worldAccelFilter.clear();
        gyroFilter.clear();
        biasX = 0; biasY = 0; biasZ = 0;
        gyroSkipFrames = 0;

        if (autoCalibrate) {
            calibrationCount = 0;
            calibSumX = 0; calibSumY = 0; calibSumZ = 0;
            lastCalibAttemptNs = 0;
        }
    }

    /**
     * 启用/禁用自动校准（启动时）
     */
    public void setAutoCalibrate(boolean enabled) {
        this.autoCalibrate = enabled;
        if (enabled) {
            calibrationCount = 0;
            calibSumX = 0; calibSumY = 0; calibSumZ = 0;
            lastCalibAttemptNs = 0;
        }
    }

    public boolean isCalibrating() {
        return autoCalibrate && calibrationCount < CALIBRATION_SAMPLES;
    }

    public boolean isCalibrationComplete() {
        return !isCalibrating();
    }

    public int getCalibrationProgress() {
        return (calibrationCount * 100) / CALIBRATION_SAMPLES;
    }

    /**
     * 手动触发陀螺仪偏置校准（取过去 300ms 平均值）
     */
    public void calibrateGyroBias() {
        if (gyroFilter.count() < 50) return;

        float sx = 0, sy = 0, sz = 0;
        float maxMag = 0;
        int n = 0;
        int samples = Math.min(gyroFilter.count(), 60);
        for (int i = gyroFilter.count() - samples; i < gyroFilter.count(); i++) {
            float[] v = gyroFilter.get(i);
            sx += v[0]; sy += v[1]; sz += v[2];
            float mag = (float)Math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
            if (mag > maxMag) maxMag = mag;
            n++;
        }
        if (n > 0 && maxMag < STATIC_GYRO_THRESHOLD) {
            biasX = sx / n;
            biasY = sy / n;
            biasZ = sz / n;
            gyroSkipFrames = 10;  // 跳过10帧陀螺仪积分，让重力修正稳定
        }
    }

    // ── 核心更新 ──

    /**
     * 主更新方法
     *
     * @param timestampNs 时间戳（纳秒）
     * @param ax 加速度 X (m/s²)
     * @param ay 加速度 Y (m/s²)
     * @param az 加速度 Z (m/s²)
     * @param gx 陀螺仪 X (rad/s)
     * @param gy 陀螺仪 Y (rad/s)
     * @param gz 陀螺仪 Z (rad/s)
     */
    public void update(long timestampNs,
                       float ax, float ay, float az,
                       float gx, float gy, float gz) {

        // ── 跳过第一帧（无 dt） ──
        if (!initialized) {
            initialized = true;
            lastTimestampNs = timestampNs;
            lastAx = ax; lastAy = ay; lastAz = az;
            lastGx = gx; lastGy = gy; lastGz = gz;
            return;
        }

        // ── 计算 dt ──
        long diff = timestampNs - lastTimestampNs;
        if (diff <= 0) diff = 1;
        double dt = diff / 1_000_000_000.0;
        deltaMs = (float)(dt * 1000.0);
        lastTimestampNs = timestampNs;

        // ── 自动校准阶段（仅当陀螺仪静止时才采样） ──
        if (autoCalibrate && calibrationCount < CALIBRATION_SAMPLES) {
            float gMag = (float)Math.sqrt(gx*gx + gy*gy + gz*gz);
            if (gMag < 1.0f) {  // ~57°/s：容忍高零偏眼镜（静态零偏可达 0.5~0.9）
                calibSumX += gx;
                calibSumY += gy;
                calibSumZ += gz;
                calibrationCount++;
                if (calibrationCount >= CALIBRATION_SAMPLES) {
                    biasX = calibSumX / CALIBRATION_SAMPLES;
                    biasY = calibSumY / CALIBRATION_SAMPLES;
                    biasZ = calibSumZ / CALIBRATION_SAMPLES;
                    gyroSkipFrames = 10;
                }
            } else if (calibrationCount > 0) {
                // 运动中断：已有样本清零重来，避免混合运动数据
                calibSumX = 0; calibSumY = 0; calibSumZ = 0;
                calibrationCount = 0;
            }
            // 兜底：静置 5 秒仍无有效样本（极端高零偏/传感器异常）→ 用原始值估算偏置，避免卡 0%
            long nowNs = timestampNs;
            if (calibrationCount == 0 && lastCalibAttemptNs == 0) lastCalibAttemptNs = nowNs;
            if (calibrationCount == 0 && lastCalibAttemptNs != 0 &&
                (nowNs - lastCalibAttemptNs) > 5_000_000_000L) {
                biasX = gx * 0.8f;
                biasY = gy * 0.8f;
                biasZ = gz * 0.8f;
                calibrationCount = CALIBRATION_SAMPLES; // 跳过后续校准
                gyroSkipFrames = 10;
            }
            lastAx = ax; lastAy = ay; lastAz = az;
            lastGx = gx; lastGy = gy; lastGz = gz;
            return;
        }

        // ── 缓存当前帧 ──
        lastAx = ax; lastAy = ay; lastAz = az;
        lastGx = gx; lastGy = gy; lastGz = gz;

        // ── 推入 FIFO（用于偏置重校准和滤波） ──
        gyroFilter.push(gx, gy, gz, timestampNs);

        // ── 防抖低通滤波 ──
        if (calibrationCount >= CALIBRATION_SAMPLES) {
            smoothGx += FILTER_ALPHA * (gx - smoothGx);
            smoothGy += FILTER_ALPHA * (gy - smoothGy);
            smoothGz += FILTER_ALPHA * (gz - smoothGz);
        } else {
            smoothGx = gx; smoothGy = gy; smoothGz = gz;
        }

        // ── 去偏置（用平滑值） ──
        float gxB = smoothGx - biasX;
        float gyB = smoothGy - biasY;
        float gzB = smoothGz - biasZ;

        // ── 统计值 ──
        accelLength = (float) Math.sqrt(ax * ax + ay * ay + az * az);
        gyroLength = (float) Math.sqrt(smoothGx*smoothGx + smoothGy*smoothGy + smoothGz*smoothGz);
        gyroBiasedLength = (float) Math.sqrt(gxB*gxB + gyB*gyB + gzB*gzB);

        // ── 死区滤波：消除微小抖动（不增加延迟） ──
        if (Math.abs(gxB) < GYRO_DEADBAND) gxB = 0;
        if (Math.abs(gyB) < GYRO_DEADBAND) gyB = 0;
        if (Math.abs(gzB) < GYRO_DEADBAND) gzB = 0;
        gyroBiasedLength = (float) Math.sqrt(gxB*gxB + gyB*gyB + gzB*gzB);

        // ── 运行时偏置跟踪（自适应速率：静止越久跟踪越快） ──
        // 用原始平滑幅值 gyroLength 做静止检测，避免去偏置后的 chicken-and-egg 陷阱
        if (gyroLength < STATIC_GYRO_THRESHOLD) {
            stationaryCount = Math.min(stationaryCount + 1, STATIONARY_FAST_FRAMES + 10);

            // 根据静止时间选择适应速率
            if (stationaryCount > STATIONARY_FAST_FRAMES) {
                biasAdaptRate = BIAS_ADAPT_RATE_FAST;
            } else if (stationaryCount > STATIONARY_MED_FRAMES) {
                biasAdaptRate = BIAS_ADAPT_RATE_MED;
            } else if (stationaryCount > STATIC_FRAMES_NEEDED) {
                biasAdaptRate = BIAS_ADAPT_RATE_SLOW;
            }

            if (stationaryCount > STATIC_FRAMES_NEEDED) {
                biasX += (gx - biasX) * biasAdaptRate;
                biasY += (gy - biasY) * biasAdaptRate;
                biasZ += (gz - biasZ) * biasAdaptRate;
                gxB = smoothGx - biasX;
                gyB = smoothGy - biasY;
                gzB = smoothGz - biasZ;
                gyroBiasedLength = (float) Math.sqrt(gxB*gxB + gyB*gyB + gzB*gzB);
            }
        } else {
            stationaryCount = 0;
            biasAdaptRate = BIAS_ADAPT_RATE_SLOW;
        }

        // ── 陀螺仪积分 ──
        if (gyroBiasedLength > 0.0001f && gyroSkipFrames <= 0) {
            float rotAxisX = gxB / gyroBiasedLength;
            float rotAxisY = gyB / gyroBiasedLength;
            float rotAxisZ = gzB / gyroBiasedLength;
            float rotAngle = gyroBiasedLength * (float)dt;

            float halfAngle = rotAngle * 0.5f;
            float sinHalf = (float) Math.sin(halfAngle);
            float dqw = (float) Math.cos(halfAngle);
            float dqx = rotAxisX * sinHalf;
            float dqy = rotAxisY * sinHalf;
            float dqz = rotAxisZ * sinHalf;

            float newQw = qw * dqw - qx * dqx - qy * dqy - qz * dqz;
            float newQx = qw * dqx + qx * dqw + qy * dqz - qz * dqy;
            float newQy = qw * dqy - qx * dqz + qy * dqw + qz * dqx;
            float newQz = qw * dqz + qx * dqy - qy * dqx + qz * dqw;
            qw = newQw; qx = newQx; qy = newQy; qz = newQz;
        }

        // ── 重力修正（Madgwick 风格每帧软修正） ──
        if (gravEnabled) {
            gravityCorrection(ax, ay, az, (float)dt);
        }

        if (gyroSkipFrames > 0) gyroSkipFrames--;

        // ── 四元数归一化 ──
        normalizeQuat();
    }

    // ── 重力修正（Madgwick 风格） ──
    // 每帧根据加速计做软修正，抵消陀螺仪漂移
    // 计算加速计指示的重力方向与当前姿态估计的重力方向的误差，用 β 修正四元数

    private void gravityCorrection(float ax, float ay, float az, float dt) {

        // 加速度或陀螺仪偏离静止 → 动态运动 → 跳过修正
        // 收紧阈值：正常佩戴时步行/点头产生的加速度变化 < 0.8 m/s²
        if (Math.abs(accelLength - 9.82f) > 0.8f) return;


        // 归一化加速度（设备坐标系中的重力方向）
        float invLen = 1.0f / accelLength;
        float aNx = ax * invLen;
        float aNy = ay * invLen;
        float aNz = az * invLen;

        // 轴交换后，重力在代码坐标系中沿 +Z（传感器 Y 映射到 code Z）
        // 推算世界 Z 轴在设备坐标系中的方向：v = q^-1 * (0, 0, 1) * q
        // = 旋转矩阵第三行 = [2*(qx*qz-qw*qy), 2*(qy*qz+qw*qx), 1-2*(qx²+qy²)]
        float vx = 2.0f * (qx * qz - qw * qy);
        float vy = 2.0f * (qy * qz + qw * qx);
        float vz = 1.0f - 2.0f * (qx * qx + qy * qy);

        // 误差 = 测量值 × 估计值（叉积）
        float ex = aNy * vz - aNz * vy;
        float ey = aNz * vx - aNx * vz;
        float ez = aNx * vy - aNy * vx;

        // 极小误差跳过（防止噪声导致持续抖动）
        float errMag = (float) Math.sqrt(ex*ex + ey*ey + ez*ez);
        if (errMag < 0.003f) return;

        // 应用修正到四元数：q += 0.5 * β * dt * q * (0, ex, ey, ez)
        // 重要：强制 dqz = 0，防止加速计水平偏置持续向 yaw 注入漂移
        // 重力修正只应纠正 roll/pitch（重力方向），不应影响 heading
        float scale = BETA * dt * 0.5f;
        float dqw = (-qx * ex - qy * ey - qz * ez) * scale;
        float dqx = ( qw * ex + qy * ez - qz * ey) * scale;
        float dqy = ( qw * ey - qx * ez + qz * ex) * scale;
        float dqz = 0;  // ← 禁止重力修正影响 yaw

        qw += dqw;
        qx += dqx;
        qy += dqy;
        // qz 不变
    }

    // ── 工具方法 ──

    /**
     * 用当前四元数旋转向量（从机身坐标系转世界坐标系）：v' = q * v * q^-1
     */
    private float[] rotateVector(float vx, float vy, float vz) {
        float vqw = -qx * vx - qy * vy - qz * vz;
        float vqx =  qw * vx + qy * vz - qz * vy;
        float vqy =  qw * vy - qx * vz + qz * vx;
        float vqz =  qw * vz + qx * vy - qy * vx;
        float resultX = vqw * -qx + vqx * qw + vqy * -qz - vqz * -qy;
        float resultY = vqw * -qy - vqx * -qz + vqy * qw + vqz * -qx;
        float resultZ = vqw * -qz + vqx * -qy - vqy * -qx + vqz * qw;
        return new float[]{resultX, resultY, resultZ};
    }

    private void normalizeQuat() {
        float norm = (float) Math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
        if (norm > 0.0001f) {
            qw /= norm; qx /= norm; qy /= norm; qz /= norm;
        }
    }

    // ── 获取姿态 ──

    public float[] getQuaternion() {
        return new float[]{qw, qx, qy, qz};
    }

    public float[] getEulerAngles() {
        float roll  = (float) Math.atan2(
            2.0f * (qw * qx + qy * qz),
            1.0f - 2.0f * (qx * qx + qy * qy));
        float pitch = (float) Math.asin(
            Math.max(-1.0f, Math.min(1.0f, 2.0f * (qw * qy - qz * qx))));
        float yaw   = (float) Math.atan2(
            2.0f * (qw * qz + qx * qy),
            1.0f - 2.0f * (qy * qy + qz * qz));
        return new float[]{roll, pitch, yaw};
    }

    public float[] getEulerAnglesDeg() {
        float[] rad = getEulerAngles();
        return new float[]{
            rad[0] * 57.29578f,
            rad[1] * 57.29578f,
            rad[2] * 57.29578f
        };
    }

    public float getAccelLength() { return accelLength; }
    public float getGyroLength() { return gyroLength; }
    public float getGyroBiasedLength() { return gyroBiasedLength; }
    public float getDeltaMs() { return deltaMs; }
    public float[] getBias() { return new float[]{biasX, biasY, biasZ}; }
    public float[] getLastBiasedGyro() { return new float[]{lastGxB, lastGyB, lastGzB}; }

    public void resetWithoutBias() {
        qw = 1.0f; qx = 0; qy = 0; qz = 0;
        initialized = false;
        gravityAligned = false;
        worldAccelFilter.clear();
        gyroFilter.clear();
        gyroSkipFrames = 0;
    }

    public void setBias(float bx, float by, float bz) {
        biasX = bx; biasY = by; biasZ = bz;
        calibrationCount = CALIBRATION_SAMPLES; // 标记校准完成
    }

    /** 缓慢修正 yaw 偏置（由视觉 yaw 漂移驱动，imX 轴 = 垂直 = yaw 轴） */
    public void adjustYawBias(float correction) {
        biasX -= correction * 0.05f;  // 负反馈：drift>0即IMU转少了→降偏置→gyB增大
    }

    // ── FIFO 滤波器（内部类） ──

    static class FifoFilter {
        private float[][] values;
        private long[] timestamps;
        private int capacity;
        private int count;
        private int head;
        private int tail;

        FifoFilter(int capacity) {
            this.capacity = capacity;
            this.values = new float[capacity][3];
            this.timestamps = new long[capacity];
        }

        void clear() {
            count = 0; head = 0; tail = 0;
        }

        void push(float x, float y, float z, long timestampNs) {
            if (count == capacity) {
                head = (head + 1) % capacity;
            } else {
                count++;
            }
            values[tail][0] = x;
            values[tail][1] = y;
            values[tail][2] = z;
            timestamps[tail] = timestampNs;
            tail = (tail + 1) % capacity;
        }

        int count() { return count; }

        float[] get(int index) {
            if (index < 0 || index >= count) return null;
            int idx = (head + index) % capacity;
            return values[idx];
        }

        float[] mean(long startTimeNs, long endTimeNs) {
            float sx = 0, sy = 0, sz = 0;
            int n = 0;
            for (int i = 0; i < count; i++) {
                int idx = (head + i) % capacity;
                if (timestamps[idx] >= startTimeNs && timestamps[idx] <= endTimeNs) {
                    sx += values[idx][0];
                    sy += values[idx][1];
                    sz += values[idx][2];
                    n++;
                }
            }
            if (n == 0) return null;
            return new float[]{sx/n, sy/n, sz/n};
        }
    }
}
