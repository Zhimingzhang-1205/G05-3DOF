package com.g05.dof3;

import android.util.Log;
import java.io.*;

/**

/**
 * ICM42688P IMU 传感器读取管理器
 * 从 Linux input 子系统(/dev/input/event*) 读取原始加速度/陀螺仪数据
 */
public class IMUManager {

    private static final String TAG = "IMUManager";
    private static final String INPUT_NAME = "icm42688p-input";

    private String inputDevicePath = null;
    private volatile boolean isRunning = false;
    private IMUListener listener;
    private Thread readThread;

    // 原始值缓存
    private int rawAccX, rawAccY, rawAccZ;
    private int rawGyroX, rawGyroY, rawGyroZ;
    private boolean accXUpdated, accYUpdated, accZUpdated;
    private boolean gyroXUpdated, gyroYUpdated, gyroZUpdated;

    // 时间戳
    private long lastTimestampSec = 0;
    private long lastTimestampUsec = 0;

    // 数据转换（ICM42688P 默认 ±4g accel / ±2000dps gyro）
    // Accel: raw / 8192.0 * 9.80665 (m/s²)
    // Gyro:  raw / 16.4   * 0.0174533 (rad/s)
    private static final float ACCEL_SCALE = 9.80665f / 8192.0f;       // m/s² per LSB
    private static final float GYRO_SCALE = 0.0174533f / 16.4f;        // rad/s per LSB

    // ── 传感器帧陀螺仪零偏（与 Imu3Dof 体坐标偏置不同，这里纠正原始值） ──
    // ── 传感器帧陀螺仪零偏 ──
    private static float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
    private static float calibSumGx, calibSumGy, calibSumGz;
    private static int calibCount;

    public static void setGyroBias(float bx, float by, float bz) {
        gyroBiasX = bx; gyroBiasY = by; gyroBiasZ = bz;
    }
    public static float[] getGyroBias() { return new float[]{gyroBiasX, gyroBiasY, gyroBiasZ}; }

    /** 开始采集陀螺仪零偏（需保持静止） */
    public static void startGyroCalib() { calibSumGx = 0; calibSumGy = 0; calibSumGz = 0; calibCount = 0; }
    public static void addGyroCalibSample(float gx, float gy, float gz) {
        calibSumGx += gx; calibSumGy += gy; calibSumGz += gz; calibCount++;
    }
    public static boolean finishGyroCalib() {
        if (calibCount < 100) return false;
        gyroBiasX = calibSumGx / calibCount;
        gyroBiasY = calibSumGy / calibCount;
        gyroBiasZ = calibSumGz / calibCount;
        return true;
    }

    // 批量上报（200Hz 下每 5 帧 = 25ms 上报一次）
    private static final int BATCH_SIZE = 1;
    private int batchCounter = 0;

    public interface IMUListener {
        void onImuData(long sec, long usec,
                       float accX, float accY, float accZ,
                       float gyroX, float gyroY, float gyroZ,
                       int rawAccX, int rawAccY, int rawAccZ,
                       int rawGyroX, int rawGyroY, int rawGyroZ);
        void onError(String error);
    }

    public void setListener(IMUListener listener) {
        this.listener = listener;
    }

    /**
     * 查找 ICM42688P input 设备路径
     */
    public String findInputDevice() {
        try {
            File inputClass = new File("/sys/class/input");
            File[] devices = inputClass.listFiles();
            if (devices != null) {
                for (File device : devices) {
                    if (device.getName().startsWith("input")) {
                        File nameFile = new File(device, "name");
                        if (nameFile.exists()) {
                            BufferedReader reader = new BufferedReader(new FileReader(nameFile));
                            String name = reader.readLine();
                            reader.close();
                            if (INPUT_NAME.equals(name)) {
                                String devPath = "/dev/input/" + device.getName().replace("input", "event");
                                Log.d(TAG, "Found ICM42688P input: " + devPath);
                                return devPath;
                            }
                        }
                    }
                }
            }

            // 备用：常见路径直接试探
            String[] commonPaths = {"/dev/input/event2", "/dev/input/event3", "/dev/input/event4"};
            for (String path : commonPaths) {
                File f = new File(path);
                if (f.exists()) return path;
            }
        } catch (Exception e) {
            Log.e(TAG, "findInputDevice error: " + e.getMessage());
        }
        return "/dev/input/event2";  // 默认
    }

    // ---- 配置接口（保留，与旧版兼容） ----
    public boolean setAccelFS(int g) { Log.d(TAG, "Accel FS: " + g + "g"); return true; }
    public boolean setAccelHz(int hz) { Log.d(TAG, "Accel Hz: " + hz + "Hz"); return true; }
    public boolean setGyroFS(int dps) { Log.d(TAG, "Gyro FS: " + dps + "dps"); return true; }
    public boolean setGyroHz(int hz) { Log.d(TAG, "Gyro Hz: " + hz + "Hz"); return true; }

    /**
     * 开始读取 IMU 数据
     */
    /**
     * 通过写入 /dev/icm42688p_misc 唤醒 IMU 传感器
     */
    private void enableImuDevice() {
        try {
            Process p = Runtime.getRuntime().exec(new String[]{"su", "-c", "echo 1 > /dev/icm42688p_misc"});
            p.waitFor();
            Log.d(TAG, "enableImuDevice: echo 1 > /dev/icm42688p_misc returned " + p.exitValue());
        } catch (Exception e) {
            Log.w(TAG, "enableImuDevice via su failed: " + e);
            try {
                // 部分设备不需要 su
                FileOutputStream fos = new FileOutputStream("/dev/icm42688p_misc");
                fos.write('1');
                fos.close();
                Log.d(TAG, "enableImuDevice: direct write done");
            } catch (Exception e2) {
                Log.w(TAG, "enableImuDevice direct write also failed: " + e2);
            }
        }
    }

    /**
     * 开始读取 IMU 数据
     */
    public void startReading() {
        if (isRunning) return;
        enableImuDevice();
        if (inputDevicePath == null) {
            inputDevicePath = findInputDevice();
        }
        isRunning = true;
        batchCounter = 0;
        resetCache();

        readThread = new Thread(() -> {
            FileInputStream fis = null;
            try {
                File deviceFile = new File(inputDevicePath);
                fis = new FileInputStream(deviceFile);
                byte[] buffer = new byte[24];
                int offset = 0;
                int bytesRead;

                while (isRunning) {
                    bytesRead = fis.read(buffer, offset, 24 - offset);
                    if (bytesRead < 0) break;
                    offset += bytesRead;
                    if (offset == 24) {
                        parseInputEvent(buffer);
                        offset = 0;
                    }
                }
            } catch (Exception e) {
                Log.e(TAG, "Read error: " + e.getMessage());
                if (listener != null) {
                    listener.onError("读取失败: " + e.getMessage());
                }
            } finally {
                if (fis != null) {
                    try { fis.close(); } catch (IOException ignored) {}
                }
            }
        });
        readThread.setPriority(Thread.MAX_PRIORITY);
        readThread.start();

        Log.d(TAG, "IMU reading started on " + inputDevicePath);
    }

    public void stopReading() {
        isRunning = false;
        if (readThread != null) {
            readThread.interrupt();
            readThread = null;
        }
        disableImuDevice();
        Log.d(TAG, "IMU reading stopped");
    }

    private void disableImuDevice() {
        try {
            Process p = Runtime.getRuntime().exec(new String[]{"su", "-c", "echo 0 > /dev/icm42688p_misc"});
            p.waitFor();
            Log.d(TAG, "disableImuDevice: echo 0 returned " + p.exitValue());
        } catch (Exception e) {
            Log.w(TAG, "disableImuDevice failed: " + e);
        }
    }

    public boolean isRunning() { return isRunning; }

    private void resetCache() {
        rawAccX = rawAccY = rawAccZ = 0;
        rawGyroX = rawGyroY = rawGyroZ = 0;
        accXUpdated = accYUpdated = accZUpdated = false;
        gyroXUpdated = gyroYUpdated = gyroZUpdated = false;
    }

    /**
     * 解析 Linux input_event (24 bytes)
     * struct input_event {
     *     struct timeval time;    // 16 bytes (tv_sec:8 + tv_usec:8 小端)
     *     __u16 type;             // 2 bytes
     *     __u16 code;             // 2 bytes
     *     __s32 value;            // 4 bytes
     * };
     *
     * EV_ABS (type=0x03):
     *   code 0x00-0x02: Accel X,Y,Z
     *   code 0x03-0x05: Gyro X,Y,Z
     */
    private void parseInputEvent(byte[] data) {
        long sec  = (data[0]  & 0xFFL) | ((data[1]  & 0xFFL) <<  8) |
                    ((data[2]  & 0xFFL) << 16) | ((data[3]  & 0xFFL) << 24) |
                    ((data[4]  & 0xFFL) << 32) | ((data[5]  & 0xFFL) << 40) |
                    ((data[6]  & 0xFFL) << 48) | ((data[7]  & 0xFFL) << 56);
        long usec = (data[8]  & 0xFFL) | ((data[9]  & 0xFFL) <<  8) |
                    ((data[10] & 0xFFL) << 16) | ((data[11] & 0xFFL) << 24) |
                    ((data[12] & 0xFFL) << 32) | ((data[13] & 0xFFL) << 40) |
                    ((data[14] & 0xFFL) << 48) | ((data[15] & 0xFFL) << 56);

        int type  = (data[16] & 0xFF) | ((data[17] & 0xFF) << 8);
        int code  = (data[18] & 0xFF) | ((data[19] & 0xFF) << 8);
        int value = (data[20] & 0xFF) | ((data[21] & 0xFF) << 8) |
                    ((data[22] & 0xFF) << 16) | ((data[23] & 0xFF) << 24);

        if (type != 0x03) return; // EV_ABS only

        switch (code) {
            case 0x00: rawAccX = value; accXUpdated = true; break;
            case 0x01: rawAccY = value; accYUpdated = true; break;
            case 0x02: rawAccZ = value; accZUpdated = true; break;
            case 0x03: rawGyroX = value; gyroXUpdated = true; break;
            case 0x04: rawGyroY = value; gyroYUpdated = true; break;
            case 0x05: rawGyroZ = value; gyroZUpdated = true; break;
        }

        // 当三轴加速度和三轴陀螺仪都收到后，算一组完整数据
        if (code == 0x02 || code == 0x05) {
            if (accXUpdated && accYUpdated && accZUpdated &&
                gyroXUpdated && gyroYUpdated && gyroZUpdated) {

                lastTimestampSec = sec;
                lastTimestampUsec = usec;

                float accX = rawAccX * ACCEL_SCALE;
                float accY = rawAccY * ACCEL_SCALE;
                float accZ = rawAccZ * ACCEL_SCALE;

                float gyroX = rawGyroX * GYRO_SCALE;
                float gyroY = rawGyroY * GYRO_SCALE;
                float gyroZ = rawGyroZ * GYRO_SCALE;

                // 偏置采集（静置校准时使用）
                addGyroCalibSample(gyroX, gyroY, gyroZ);

                // 批量上报（降噪控制）
                batchCounter++;
                if (batchCounter >= BATCH_SIZE) {
                    batchCounter = 0;
                    float gx = gyroX - gyroBiasX;
                    float gy = gyroY - gyroBiasY;
                    float gz = gyroZ - gyroBiasZ;
                    if (listener != null)
                        listener.onImuData(lastTimestampSec, lastTimestampUsec,
                            accX, accY, accZ, gx, gy, gz,
                            rawAccX, rawAccY, rawAccZ,
                            rawGyroX, rawGyroY, rawGyroZ);
                }

                accXUpdated = accYUpdated = accZUpdated = false;
                gyroXUpdated = gyroYUpdated = gyroZUpdated = false;
            }
        }
    }
}
