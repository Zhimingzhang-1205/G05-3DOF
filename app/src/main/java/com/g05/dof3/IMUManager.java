package com.g05.dof3;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.util.Log;

/**
 * IMU 传感器管理类
 * 使用 Android TYPE_ROTATION_VECTOR，系统级 accel+gyro+mag 融合
 * 直接输出世界坐标系四元数，无需轴交换/偏置校准/重力修正
 */
public class IMUManager implements SensorEventListener {

    private static final String TAG = "IMUManager";

    private SensorManager sensorManager;
    private Sensor rotationVectorSensor;

    private volatile boolean isRunning = false;
    private RotationVectorListener listener;

    // 最新四元数
    private volatile float latestQw = 1.0f, latestQx = 0, latestQy = 0, latestQz = 0;
    private long latestTimestampSec;
    private long latestTimestampUsec;

    // 时间戳同步
    private long baseRealtimeMs;
    private long baseElapsedNs;

    public interface RotationVectorListener {
        void onRotationVector(long sec, long usec,
                              float qw, float qx, float qy, float qz);
        void onError(String error);
    }

    public void setListener(RotationVectorListener listener) {
        this.listener = listener;
    }

    /**
     * 初始化旋转矢量传感器
     */
    public void init(Context context) {
        sensorManager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
        if (sensorManager == null) {
            Log.e(TAG, "SensorManager not available");
            return;
        }
        rotationVectorSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        if (rotationVectorSensor == null) {
            Log.w(TAG, "No ROTATION_VECTOR sensor, falling back to GAME_ROTATION_VECTOR");
            rotationVectorSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        }
        if (rotationVectorSensor == null) {
            Log.e(TAG, "No rotation vector sensor available");
        }
    }

    public boolean isRotationVectorAvailable() {
        return rotationVectorSensor != null;
    }

    public boolean enableDevice() { return true; }
    public boolean disableDevice() { return true; }
    public boolean setAccelFS(int g) { return true; }
    public boolean setAccelHz(int hz) { return true; }
    public boolean setGyroFS(int dps) { return true; }
    public boolean setGyroHz(int hz) { return true; }

    /**
     * 开始读取旋转矢量数据
     */
    public void startReading() {
        if (isRunning) return;
        if (sensorManager == null || rotationVectorSensor == null) {
            if (listener != null) {
                listener.onError("旋转矢量传感器不可用");
            }
            return;
        }

        baseRealtimeMs = System.currentTimeMillis();
        baseElapsedNs = System.nanoTime();
        isRunning = true;

        sensorManager.registerListener(this, rotationVectorSensor, SensorManager.SENSOR_DELAY_FASTEST);
        Log.d(TAG, "RotationVector reading started");
    }

    /**
     * 停止读取
     */
    public void stopReading() {
        isRunning = false;
        if (sensorManager != null) {
            sensorManager.unregisterListener(this);
        }
        Log.d(TAG, "RotationVector reading stopped");
    }

    public boolean isRunning() { return isRunning; }

    /**
     * 获取最新四元数（线程安全）
     */
    public float[] getLatestQuaternion() {
        return new float[]{latestQw, latestQx, latestQy, latestQz};
    }

    // =====================
    // SensorEventListener
    // =====================

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (!isRunning) return;

        // 时间戳
        long elapsedNs = System.nanoTime() - baseElapsedNs;
        long realtimeMs = baseRealtimeMs + elapsedNs / 1_000_000L;
        latestTimestampSec = realtimeMs / 1000L;
        latestTimestampUsec = (realtimeMs % 1000L) * 1000L;

        if (event.sensor.getType() == Sensor.TYPE_ROTATION_VECTOR ||
            event.sensor.getType() == Sensor.TYPE_GAME_ROTATION_VECTOR) {

            // 从旋转矢量提取四元数
            // event.values[0~3] = (x*sin(θ/2), y*sin(θ/2), z*sin(θ/2), cos(θ/2))
            // 但 Android API 中 ROTATION_VECTOR 是 unit quaternion: (q1, q2, q3, q0)
            float[] quat = new float[4];
            SensorManager.getQuaternionFromVector(quat, event.values);
            // quat = (qx, qy, qz, qw) — Android 格式

            latestQw = quat[3];
            latestQx = quat[0];
            latestQy = quat[1];
            latestQz = quat[2];

            if (listener != null) {
                listener.onRotationVector(
                    latestTimestampSec, latestTimestampUsec,
                    latestQw, latestQx, latestQy, latestQz);
            }
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {}
}
