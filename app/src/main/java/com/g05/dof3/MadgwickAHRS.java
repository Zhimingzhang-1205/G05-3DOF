package com.g05.dof3;

/**
 * Madgwick AHRS 滤波器
 * 融合加速度计 + 陀螺仪 (6轴, 无磁力计) 计算 3DOF 姿态
 *
 * 参考文献：
 *   S. O. H. Madgwick, "An efficient orientation filter for inertial
 *   and inertial/magnetic sensor arrays"
 *
 * 输出：四元数 q0 q1 q2 q3 (w x y z)
 * 可转换为 Roll/Pitch/Yaw (欧拉角)
 */
public class MadgwickAHRS {

    private static final float BETA = 0.1f;    // 梯度下降增益 (陀螺仪权重修正量)
    private static final float ZETA = 0.015f;  // 陀螺仪漂移补偿

    // 四元数 (w, x, y, z)
    private float q0 = 1.0f;
    private float q1 = 0.0f;
    private float q2 = 0.0f;
    private float q3 = 0.0f;

    // 陀螺仪漂移偏置
    private float bx = 0.0f;
    private float by = 0.0f;
    private float bz = 0.0f;

    // 采样率
    private float sampleRate = 200.0f;
    private float samplePeriod = 1.0f / 200.0f;

    // 选项
    private boolean autoCalibrate = true;
    private volatile int calibrationSamples = 0;
    private static final int CALIBRATION_COUNT = 100;

    // 陀螺仪偏置累积 (校准用)
    private float gyroBiasX = 0.0f;
    private float gyroBiasY = 0.0f;
    private float gyroBiasZ = 0.0f;

    /**
     * 设置采样率
     */
    public void setSampleRate(float rate) {
        this.sampleRate = rate;
        this.samplePeriod = 1.0f / rate;
    }

    /**
     * 设置梯度下降增益 (BETA)
     * 越小 → 更依赖陀螺仪（平滑但漂移）
     * 越大 → 更依赖加速度计（抗漂移但噪声大）
     * 典型值 0.1 ~ 0.5
     */
    public void setBeta(float beta) {
        BETA_VALUE = beta;
    }
    private float BETA_VALUE = BETA;

    /**
     * 启用/禁用陀螺仪自动校准
     */
    public void setAutoCalibrate(boolean enabled) {
        this.autoCalibrate = enabled;
    }

    /**
     * 是否正在自动校准中
     */
    public boolean isCalibrating() {
        return autoCalibrate && calibrationSamples < CALIBRATION_COUNT;
    }

    /**
     * 获取校准进度 (0-100)
     */
    public int getCalibrationProgress() {
        return (calibrationSamples * 100) / CALIBRATION_COUNT;
    }

    /**
     * 自动校准是否已完成
     */
    public boolean isCalibrationComplete() {
        return !isCalibrating();
    }

    /**
     * 重置四元数到初始朝向
     */
    public void reset() {
        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;
        bx = 0.0f; by = 0.0f; bz = 0.0f;
        calibrationSamples = 0;
        gyroBiasX = 0; gyroBiasY = 0; gyroBiasZ = 0;
    }

    /**
     * 获取当前四元数（副本）
     */
    public float[] getQuaternion() {
        return new float[]{q0, q1, q2, q3};
    }

    /**
     * 获取 Roll/Pitch/Yaw (弧度)
     * Roll: 绕X轴旋转 (左右倾斜)
     * Pitch: 绕Y轴旋转 (俯仰)
     * Yaw: 绕Z轴旋转 (偏航)
     */
    public float[] getEulerAngles() {
        float roll  = (float) Math.atan2(
            2.0f * (q0 * q1 + q2 * q3),
            1.0f - 2.0f * (q1 * q1 + q2 * q2));

        float pitch = (float) Math.asin(
            2.0f * (q0 * q2 - q3 * q1));

        float yaw   = (float) Math.atan2(
            2.0f * (q0 * q3 + q1 * q2),
            1.0f - 2.0f * (q2 * q2 + q3 * q3));

        return new float[]{roll, pitch, yaw};
    }

    /**
     * 获取 Roll/Pitch/Yaw (度)
     */
    public float[] getEulerAnglesDeg() {
        float[] rad = getEulerAngles();
        return new float[]{
            rad[0] * 57.29578f,
            rad[1] * 57.29578f,
            rad[2] * 57.29578f
        };
    }

    /**
     * 核心更新 (每收到一组IMU数据调用一次)
     *
     * @param gx 陀螺仪 X (rad/s)
     * @param gy 陀螺仪 Y (rad/s)
     * @param gz 陀螺仪 Z (rad/s)
     * @param ax 加速度计 X (m/s²)
     * @param ay 加速度计 Y (m/s²)
     * @param az 加速度计 Z (m/s²)
     */
    public void update(float gx, float gy, float gz,
                       float ax, float ay, float az) {

        // ===== 1. 陀螺仪自动校准 =====
        if (autoCalibrate && calibrationSamples < CALIBRATION_COUNT) {
            gyroBiasX += gx;
            gyroBiasY += gy;
            gyroBiasZ += gz;
            calibrationSamples++;

            if (calibrationSamples >= CALIBRATION_COUNT) {
                gyroBiasX /= CALIBRATION_COUNT;
                gyroBiasY /= CALIBRATION_COUNT;
                gyroBiasZ /= CALIBRATION_COUNT;
            }
            // 校准期间不更新姿态
            return;
        }

        // 减去陀螺仪偏置
        float gxCorrected = gx - gyroBiasX;
        float gyCorrected = gy - gyroBiasY;
        float gzCorrected = gz - gyroBiasZ;

        // ===== 2. 归一化加速度计向量 =====
        float norm = (float) Math.sqrt(ax * ax + ay * ay + az * az);
        if (norm == 0.0f) return;
        float axN = ax / norm;
        float ayN = ay / norm;
        float azN = az / norm;

        // ===== 3. 梯度下降法：计算目标方向 =====
        // 从当前四元数预测的重力方向
        float f1 = 2.0f * (q1 * q3 - q0 * q2) - axN;
        float f2 = 2.0f * (q0 * q1 + q2 * q3) - ayN;
        float f3 = 2.0f * (0.5f - q1 * q1 - q2 * q2) - azN;

        // Jacobian of f
        float j11 = -2.0f * q2;
        float j12 =  2.0f * q3;
        float j13 = -2.0f * q0;
        float j14 =  2.0f * q1;

        float j21 =  2.0f * q1;
        float j22 =  2.0f * q0;
        float j23 =  2.0f * q3;
        float j24 =  2.0f * q2;

        float j31 =  0.0f;
        float j32 = -4.0f * q1;
        float j33 = -4.0f * q2;
        float j34 =  0.0f;

        // 梯度 = J^T * f
        float s0 = j11 * f1 + j21 * f2 + j31 * f3;
        float s1 = j12 * f1 + j22 * f2 + j32 * f3;
        float s2 = j13 * f1 + j23 * f2 + j33 * f3;
        float s3 = j14 * f1 + j24 * f2 + j34 * f3;

        // 归一化梯度
        float sNorm = (float) Math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        if (sNorm > 0.0f) {
            s0 /= sNorm;
            s1 /= sNorm;
            s2 /= sNorm;
            s3 /= sNorm;
        }

        // ===== 4. 陀螺仪积分 + 梯度下降修正 =====
        // 补偿陀螺仪漂移
        bx += ZETA * samplePeriod * s0;
        by += ZETA * samplePeriod * s1;
        bz += ZETA * samplePeriod * s2;

        float gxB = gxCorrected - bx;
        float gyB = gyCorrected - by;
        float gzB = gzCorrected - bz;

        // 四元数导数
        float qDot0 = 0.5f * (-q1 * gxB - q2 * gyB - q3 * gzB);
        float qDot1 = 0.5f * ( q0 * gxB + q2 * gzB - q3 * gyB);
        float qDot2 = 0.5f * ( q0 * gyB - q1 * gzB + q3 * gxB);
        float qDot3 = 0.5f * ( q0 * gzB + q1 * gyB - q2 * gxB);

        // 梯度下降修正项
        qDot0 -= BETA_VALUE * s0;
        qDot1 -= BETA_VALUE * s1;
        qDot2 -= BETA_VALUE * s2;
        qDot3 -= BETA_VALUE * s3;

        // 积分
        q0 += qDot0 * samplePeriod;
        q1 += qDot1 * samplePeriod;
        q2 += qDot2 * samplePeriod;
        q3 += qDot3 * samplePeriod;

        // 重新归一化
        float qNorm = (float) Math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (qNorm > 0.0f) {
            q0 /= qNorm;
            q1 /= qNorm;
            q2 /= qNorm;
            q3 /= qNorm;
        }
    }
}
