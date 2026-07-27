package com.g05.dof3;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.util.Log;

/**
 * IMU 传感器管理类
 * 使用 Android 标准 Sensor API，无需 root / system 权限
 *
 * 数据坐标系符合 Android 规范：
 * - 加速度: m/s² (Sensor.TYPE_ACCELEROMETER)
 * - 陀螺仪: rad/s (Sensor.TYPE_GYROSCOPE)
 */
public class IMUManager implements SensorEventListener {

    private static final String TAG = "IMUManager";

    private SensorManager sensorManager;
    private Sensor accelerometer;
    private Sensor gyroscope;

    private volatile boolean isRunning = false;
    private IMUListener listener;

    // 最新传感器数据
    private float latestAx, latestAy, latestAz;
    private float latestGx, latestGy, latestGz;
    private boolean hasAccel = false;
    private boolean hasGyro = false;

    // 传感器轴映射（IMU BMI270 安装：Y向上，Z向前，X左右）
    // 旋转映射: sensor X(Pitch)→code gyroY, sensor Y(Yaw)→code gyroZ, sensor Z(Roll)→code gyroX
    private static final int AXIS_X = 0, AXIS_Y = 1, AXIS_Z = 2;
    // 加速度计 Y 已经朝上，不需要交换
    private boolean swapAccel = false;
    // 陀螺仪需要循环旋转 X→Y→Z→X
    private boolean swapGyro = true;

    // 时间戳（纳秒，使用 System.nanoTime 对齐）
    private long baseRealtimeMs;
    private long baseElapsedNs;
    private long latestTimestampSec;
    private long latestTimestampUsec;

    // 通知间隔
    private int notifyInterval = 1;
    private int notifyCounter = 0;

    public interface IMUListener {
        void onDataReceived(long sec, long usec,
                            float accX, float accY, float accZ,
                            float gyroX, float gyroY, float gyroZ);
        void onError(String error);
    }

    public void setListener(IMUListener listener) {
        this.listener = listener;
    }

    public void setNotifyInterval(int interval) {
        this.notifyInterval = Math.max(1, interval);
    }

    /**
     * 初始化 SensorManager（需传入 Context）
     */
    public void init(Context context) {
        sensorManager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
        if (sensorManager == null) {
            Log.e(TAG, "SensorManager not available");
            return;
        }
        accelerometer = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        gyroscope = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);

        if (accelerometer == null) {
            Log.w(TAG, "No accelerometer sensor");
        }
        if (gyroscope == null) {
            Log.w(TAG, "No gyroscope sensor");
        }
    }

    /**
     * 开启传感器
     */
    public boolean enableDevice() {
        // Sensor API 不需要硬件开关，由系统管理
        Log.d(TAG, "IMU device enabled (Sensor API)");
        return true;
    }

    /**
     * 关闭传感器
     */
    public boolean disableDevice() {
        Log.d(TAG, "IMU device disabled (Sensor API)");
        return true;
    }

    public boolean setAccelFS(int g) {
        // Sensor API 自动处理量程
        Log.d(TAG, "Accel FS: " + g + "g (ignored, auto)");
        return true;
    }

    public boolean setAccelHz(int hz) {
        Log.d(TAG, "Accel Hz: " + hz + "Hz (ignored, auto)");
        return true;
    }

    public boolean setGyroFS(int dps) {
        Log.d(TAG, "Gyro FS: " + dps + "dps (ignored, auto)");
        return true;
    }

    public boolean setGyroHz(int hz) {
        Log.d(TAG, "Gyro Hz: " + hz + "Hz (ignored, auto)");
        return true;
    }

    /**
     * 开始读取传感器数据
     */
    public void startReading() {
        if (isRunning) return;
        if (sensorManager == null) {
            if (listener != null) {
                listener.onError("SensorManager 未初始化");
            }
            return;
        }
        if (accelerometer == null && gyroscope == null) {
            if (listener != null) {
                listener.onError("无可用 IMU 传感器");
            }
            return;
        }

        baseRealtimeMs = System.currentTimeMillis();
        baseElapsedNs = System.nanoTime();
        hasAccel = false;
        hasGyro = false;
        notifyCounter = 0;
        isRunning = true;

        // 注册监听器（SENSOR_DELAY_FASTEST ≈ 200Hz）
        if (accelerometer != null) {
            sensorManager.registerListener(this, accelerometer, SensorManager.SENSOR_DELAY_FASTEST);
        }
        if (gyroscope != null) {
            sensorManager.registerListener(this, gyroscope, SensorManager.SENSOR_DELAY_FASTEST);
        }

        Log.d(TAG, "Sensor reading started");
    }

    /**
     * 停止读取传感器数据
     */
    public void stopReading() {
        isRunning = false;
        if (sensorManager != null) {
            sensorManager.unregisterListener(this);
        }
        Log.d(TAG, "Sensor reading stopped");
    }

    // =====================
    // SensorEventListener
    // =====================

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (!isRunning) return;

        // 计算同步的时间戳（秒/微秒格式，与之前兼容）
        long elapsedNs = System.nanoTime() - baseElapsedNs;
        long realtimeMs = baseRealtimeMs + elapsedNs / 1_000_000L;
        latestTimestampSec = realtimeMs / 1000L;
        latestTimestampUsec = (realtimeMs % 1000L) * 1000L;

        if (event.sensor.getType() == Sensor.TYPE_ACCELEROMETER) {
            float rawX = event.values[0];
            float rawY = event.values[1];
            float rawZ = event.values[2];
            if (swapAccel) {
                // X→Y→Z→X 循环
                latestAx = rawZ;
                latestAy = rawX;
                latestAz = rawY;
            } else {
                latestAx = rawX;
                latestAy = rawY;
                latestAz = rawZ;
            }
            hasAccel = true;
        } else if (event.sensor.getType() == Sensor.TYPE_GYROSCOPE) {
            float rawX = event.values[0];
            float rawY = event.values[1];
            float rawZ = event.values[2];
            if (swapGyro) {
                // X→Y→Z→X 循环：sensor X(→code Pitch), sensor Y(→code Yaw), sensor Z(→code Roll)
                // pitch 取反：低头为正 gyroX → 负 pitch → 画面下移（正确）
                latestGx = rawZ;  // sensor Z → code X (Roll)
                latestGy = -rawX; // sensor X → code Y (Pitch) 取反
                latestGz = rawY;  // sensor Y → code Z (Yaw)
            } else {
                latestGx = rawX;
                latestGy = rawY;
                latestGz = rawZ;
            }
            hasGyro = true;
        }

        // 两组数据都到齐了才通知
        if (hasAccel && hasGyro) {
            notifyCounter++;
            if (notifyCounter >= notifyInterval) {
                notifyCounter = 0;
                hasAccel = false;
                hasGyro = false;
                if (listener != null) {
                    listener.onDataReceived(
                        latestTimestampSec, latestTimestampUsec,
                        latestAx, latestAy, latestAz,
                        latestGx, latestGy, latestGz);
                }
            }
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
        // 不需要处理
    }

    public boolean isRunning() {
        return isRunning;
    }
}
