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

    // ── 重力修正 ──
    private static final long DUR_300MS_NS = 300_000_000L;
    private static final long DUR_20MS_NS = 20_000_000L;

    private long levelTimestampNs = 0;    // 最近一次"稳定"的时刻
    private float errorAngle = 0;          // 待修正的角度量
    private float errorAxisX, errorAxisY, errorAxisZ; // 修正轴
    private boolean useLongDuration = true; // true=300ms, false=20ms
    private boolean gravEnabled = true;
    private int gravFlags;

    // ── 陀螺仪偏置 ──
    private float biasX, biasY, biasZ;

    // ── 自动校准 ──
    private boolean autoCalibrate = true;
    private int calibrationCount = 0;
    private float calibSumX, calibSumY, calibSumZ;
    private static final int CALIBRATION_SAMPLES = 150; // 约 0.75s @ 200Hz

    // ── 运行状态 ──
    private boolean initialized = false;  // 是否收到过第一帧
    private boolean gravityAligned = false; // 是否已完成重力对齐

    // ── 调试统计 ──
    private float accelLength;
    private float gyroLength;
    private float gyroBiasedLength;
    private float deltaMs;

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

        // 目标：设备坐标系的重力方向 → 世界坐标系 (0, -1, 0)（向下）
        // rotateVector(gx, gy, gz) 应等于 (0, -1, 0)
        // 计算从 (gx,gy,gz) 到 (0,-1,0) 的旋转四元数

        float[] from = {gx, gy, gz};
        float[] to = {0, -1, 0};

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
        errorAngle = 0;
        levelTimestampNs = 0;
        worldAccelFilter.clear();
        gyroFilter.clear();
        biasX = 0; biasY = 0; biasZ = 0;

        if (autoCalibrate) {
            calibrationCount = 0;
            calibSumX = 0; calibSumY = 0; calibSumZ = 0;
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
     * 等效于 Monado 的 `gyro_bias.manually_fire`
     */
    public void calibrateGyroBias() {
        if (gyroFilter.count() < 50) return; // 数据不够

        float sx = 0, sy = 0, sz = 0;
        int n = 0;
        // 取最近 300ms 或 60 个样本
        int samples = Math.min(gyroFilter.count(), 60);
        for (int i = gyroFilter.count() - samples; i < gyroFilter.count(); i++) {
            float[] v = gyroFilter.get(i);
            sx += v[0]; sy += v[1]; sz += v[2];
            n++;
        }
        if (n > 0) {
            biasX = sx / n;
            biasY = sy / n;
            biasZ = sz / n;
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

        // ── 自动校准阶段 ──
        if (autoCalibrate && calibrationCount < CALIBRATION_SAMPLES) {
            calibSumX += gx;
            calibSumY += gy;
            calibSumZ += gz;
            calibrationCount++;
            if (calibrationCount >= CALIBRATION_SAMPLES) {
                biasX = calibSumX / CALIBRATION_SAMPLES;
                biasY = calibSumY / CALIBRATION_SAMPLES;
                biasZ = calibSumZ / CALIBRATION_SAMPLES;
            }
            // 校准期间仍保存 last 数据，但不更新姿态
            lastAx = ax; lastAy = ay; lastAz = az;
            lastGx = gx; lastGy = gy; lastGz = gz;
            return;
        }

        // ── 缓存当前帧 ──
        lastAx = ax; lastAy = ay; lastAz = az;
        lastGx = gx; lastGy = gy; lastGz = gz;

        // ── 去偏置 ──
        float gxB = gx - biasX;
        float gyB = gy - biasY;
        float gzB = gz - biasZ;

        // ── 统计值 ──
        accelLength = (float) Math.sqrt(ax * ax + ay * ay + az * az);
        gyroLength = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
        gyroBiasedLength = (float) Math.sqrt(gxB * gxB + gyB * gyB + gzB * gzB);

        // ── 将加速度转到世界空间（进 FIFO） ──
        float waX, waY, waZ;
        float[] worldAccel = rotateVector(ax, ay, az);
        waX = -worldAccel[0]; // 世界空间重力是 -Z（习惯约定）
        waY = -worldAccel[1];
        waZ = -worldAccel[2];
        worldAccelFilter.push(waX, waY, waZ, timestampNs);

        // ── 陀螺仪进 FIFO（供偏置校准） ──
        gyroFilter.push(gx, gy, gz, timestampNs);

        // ── 陀螺仪积分 ──
        if (gyroBiasedLength > 0.0001f) {
            float rotAxisX = gxB / gyroBiasedLength;
            float rotAxisY = gyB / gyroBiasedLength;
            float rotAxisZ = gzB / gyroBiasedLength;
            float rotAngle = gyroBiasedLength * (float)dt;

            // 从 angle/axis 构造增量四元数
            float halfAngle = rotAngle * 0.5f;
            float sinHalf = (float) Math.sin(halfAngle);
            float dqw = (float) Math.cos(halfAngle);
            float dqx = rotAxisX * sinHalf;
            float dqy = rotAxisY * sinHalf;
            float dqz = rotAxisZ * sinHalf;

            // q = q * dq
            float newQw = qw * dqw - qx * dqx - qy * dqy - qz * dqz;
            float newQx = qw * dqx + qx * dqw + qy * dqz - qz * dqy;
            float newQy = qw * dqy - qx * dqz + qy * dqw + qz * dqx;
            float newQz = qw * dqz + qx * dqy - qy * dqx + qz * dqw;
            qw = newQw; qx = newQx; qy = newQy; qz = newQz;
        }

        // ── 重力修正 ──
        if (gravEnabled) {
            gravityCorrection(timestampNs, gxB, gyB, gzB, dt);
        }

        // ── 四元数归一化（防浮点漂移） ──
        normalizeQuat();
    }

    // ── 重力修正（Monado 风格） ──

    private void gravityCorrection(long timestampNs,
                                   float gxB, float gyB, float gzB,
                                   double dt) {

        long durNs = useLongDuration ? DUR_300MS_NS : DUR_20MS_NS;

        float gravityTolerance = 0.5f;  // 加速度偏离 1g 容忍度（放宽）
        float gyroTolerance = 0.5f;      // 角速度静止阈值（放宽，防漂移阻塞修正）
        float minTiltError = 0.003f;     // 最小修正角度（更敏感）
        float maxTiltError = 0.002f;     // 低于此视为已修完

        // ── 检测是否稳定 ──
        boolean isAccel = Math.abs(accelLength - 9.82f) >= gravityTolerance;
        boolean isRotating = gyroBiasedLength >= gyroTolerance;

        if (isAccel || isRotating) {
            levelTimestampNs = timestampNs; // 不稳定→重置计时器
        }

        // ── 稳定持续足够久 → 计算修正量 ──
        long levelNs = levelTimestampNs + durNs;
        if (levelNs < timestampNs) {
            levelTimestampNs = timestampNs; // 重置

            // 取稳定期内的加速度均值
            long startTime = timestampNs - durNs;
            float[] mean = worldAccelFilter.mean(startTime, timestampNs);
            if (mean == null) return;

            float meanLen = (float) Math.sqrt(mean[0]*mean[0] + mean[1]*mean[1] + mean[2]*mean[2]);
            if (Math.abs(meanLen - 9.82f) < gravityTolerance) {
                // 重力方向应为 (0, 1, 0)（约定 Y 轴向上）
                // 计算"当前认为的向上"与"重力指示的向上"之间的误差
                // tilt = cross(up, accel_mean) ≈ (meanZ, 0, -meanX) 优化版本
                float tiltX = mean[2];
                float tiltY = 0;
                float tiltZ = -mean[0];

                float tiltLen = (float) Math.sqrt(tiltX*tiltX + tiltY*tiltY + tiltZ*tiltZ);
                if (tiltLen > 0.0001f) {
                    tiltX /= tiltLen;
                    tiltY /= tiltLen;
                    tiltZ /= tiltLen;
                }

                float[] meanNorm = normalize(mean[0], mean[1], mean[2]);
                float tiltAngle = angleBetween(0, 1, 0, meanNorm[0], meanNorm[1], meanNorm[2]);

                if (tiltAngle > maxTiltError) {
                    errorAngle = tiltAngle;
                    errorAxisX = tiltX;
                    errorAxisY = tiltY;
                    errorAxisZ = tiltZ;
                }
            }
        }

        // ── 执行修正 ──
        if (errorAngle > minTiltError) {
            float maxRadians = (float)(Math.PI * dt / 2.0);   // 180° 每 2s（运动时，更快）
            float minRadians = (float)(Math.PI * dt / 20.0);  // 180° 每 20s（静止时，更快）

            // 0.5 * gyro_length 作为单位比例因子
            float correction = 0.5f * gyroBiasedLength * maxRadians;
            correction = Math.max(minRadians, Math.min(maxRadians, correction));
            correction = -Math.min(correction, errorAngle);

            errorAngle += correction;

            // 应用修正
            float halfCorr = correction * 0.5f;
            float sinHalf = (float) Math.sin(halfCorr);
            float cqw = (float) Math.cos(halfCorr);
            float cqx = errorAxisX * sinHalf;
            float cqy = errorAxisY * sinHalf;
            float cqz = errorAxisZ * sinHalf;

            // q_corr * q
            float nqw = cqw * qw - cqx * qx - cqy * qy - cqz * qz;
            float nqx = cqw * qx + cqx * qw + cqy * qz - cqz * qy;
            float nqy = cqw * qy - cqx * qz + cqy * qw + cqz * qx;
            float nqz = cqw * qz + cqx * qy - cqy * qx + cqz * qw;
            qw = nqw; qx = nqx; qy = nqy; qz = nqz;
        }
    }

    // ── 工具方法 ──

    /**
     * 用当前四元数旋转向量（从机身坐标系转世界坐标系）：v' = q * v * q^-1
     */
    private float[] rotateVector(float vx, float vy, float vz) {
        // q * v (其中 v 是纯四元数)
        float vqw = -qx * vx - qy * vy - qz * vz;
        float vqx =  qw * vx + qy * vz - qz * vy;
        float vqy =  qw * vy - qx * vz + qz * vx;
        float vqz =  qw * vz + qx * vy - qy * vx;
        // (q * v) * q^-1 (其中 q^-1 = (qw, -qx, -qy, -qz))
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

    private float[] normalize(float x, float y, float z) {
        float len = (float) Math.sqrt(x*x + y*y + z*z);
        if (len > 0.0001f) return new float[]{x/len, y/len, z/len};
        return new float[]{0, 0, 0};
    }

    private float angleBetween(float x1, float y1, float z1,
                                float x2, float y2, float z2) {
        float dot = x1*x2 + y1*y2 + z1*z2;
        dot = Math.max(-1, Math.min(1, dot));
        return (float) Math.acos(dot);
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
            2.0f * (qw * qy - qz * qx));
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

    // ── FIFO 滤波器（内部类） ──

    /**
     * 简化版 FIFO 滤波器，存储 float[3] + 时间戳
     */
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
                // 覆盖最旧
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

        /**
         * 取 [startTimeNs, endTimeNs] 时间范围内的平均值
         */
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
