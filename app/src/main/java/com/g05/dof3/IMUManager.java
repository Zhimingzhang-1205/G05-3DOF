package com.g05.dof3;

import android.content.Context;
import android.util.Log;
import java.io.*;

/**
 * ICM42688P IMU 传感器管理类
 * 从 /dev/icm42688p_misc + linux input 子系统读取加速度/陀螺仪数据
 * 从 S09-MT/IMU-APP 移植并优化
 */
public class IMUManager {
    private static final String TAG = "IMUManager";
    private static final String INPUT_NAME = "icm42688p-input";

    private String inputDevicePath = null;
    private volatile boolean isRunning = false;
    private IMUListener listener;
    private Thread readThread;

    // 原始数据缓存
    private int rawAccX, rawAccY, rawAccZ;
    private int rawGyroX, rawGyroY, rawGyroZ;
    private boolean accXUpdated, accYUpdated, accZUpdated;
    private boolean gyroXUpdated, gyroYUpdated, gyroZUpdated;

    // 最新时间戳
    private long lastTimestampSec = 0;
    private long lastTimestampUsec = 0;

    // 采样率配置
    private int accelHz = 200;
    private int gyroHz = 200;

    // 通知间隔（以数据组数计）
    private int notifyInterval = 1; // 默认每组都通知

    public interface IMUListener {
        void onDataReceived(long sec, long usec,
                            float accX, float accY, float accZ,
                            float gyroX, float gyroY, float gyroZ);
        void onError(String error);
    }

    public void setListener(IMUListener listener) {
        this.listener = listener;
    }

    /**
     * 设置通知频率
     * @param interval 每 N 组数据通知一次
     */
    public void setNotifyInterval(int interval) {
        this.notifyInterval = Math.max(1, interval);
    }

    private String findInputDevice() {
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
                                String devicePath = "/dev/input/" +
                                    device.getName().replace("input", "event");
                                Log.d(TAG, "Found IMU device: " + devicePath);
                                return devicePath;
                            }
                        }
                    }
                }
            }

            // Fallback
            String[] commonPaths = {
                "/dev/input/event2", "/dev/input/event3", "/dev/input/event4"
            };
            for (String path : commonPaths) {
                File f = new File(path);
                if (f.exists()) {
                    try {
                        String inputDir = path.replace("/dev/input/", "input")
                            .replace("event", "input");
                        File nf = new File("/sys/class/input/" + inputDir + "/name");
                        if (nf.exists()) {
                            BufferedReader r = new BufferedReader(new FileReader(nf));
                            String name = r.readLine();
                            r.close();
                            if (INPUT_NAME.equals(name)) return path;
                        }
                    } catch (Exception ignored) {}
                }
            }
        } catch (Exception e) {
            Log.e(TAG, "Error finding input device: " + e.getMessage());
        }

        return "/dev/input/event2";
    }

    public boolean setAccelFS(int g) {
        Log.d(TAG, "Accel FS: " + g + "g");
        return true;
    }

    public boolean setAccelHz(int hz) {
        this.accelHz = hz;
        Log.d(TAG, "Accel Hz: " + hz + "Hz");
        return true;
    }

    public boolean setGyroFS(int dps) {
        Log.d(TAG, "Gyro FS: " + dps + "dps");
        return true;
    }

    public boolean setGyroHz(int hz) {
        this.gyroHz = hz;
        Log.d(TAG, "Gyro Hz: " + hz + "Hz");
        return true;
    }

    /**
     * 开启 IMU 设备（电源控制）
     */
    public boolean enableDevice() {
        try {
            File devNode = new File("/dev/icm42688p_misc");
            if (devNode.exists()) {
                FileWriter fw = new FileWriter(devNode);
                fw.write("1");
                fw.close();
                Log.d(TAG, "IMU device enabled");
                return true;
            }
        } catch (Exception e) {
            Log.w(TAG, "enableDevice failed (non-fatal): " + e.getMessage());
        }
        return false;
    }

    /**
     * 关闭 IMU 设备（电源控制）
     */
    public boolean disableDevice() {
        try {
            File devNode = new File("/dev/icm42688p_misc");
            if (devNode.exists()) {
                FileWriter fw = new FileWriter(devNode);
                fw.write("0");
                fw.close();
                Log.d(TAG, "IMU device disabled");
                return true;
            }
        } catch (Exception e) {
            Log.w(TAG, "disableDevice failed (non-fatal): " + e.getMessage());
        }
        return false;
    }

    /**
     * 尝试通过 su 修复设备节点权限
     */
    private boolean fixDevicePermissions() {
        try {
            Process su = Runtime.getRuntime().exec("su");
            DataOutputStream os = new DataOutputStream(su.getOutputStream());
            os.writeBytes("chmod 666 " + inputDevicePath + "\n");
            os.writeBytes("chmod 666 /dev/icm42688p_misc\n");
            os.writeBytes("exit\n");
            os.flush();
            int ret = su.waitFor();
            Log.d(TAG, "fixDevicePermissions via su returned " + ret);
            return ret == 0;
        } catch (Exception e) {
            Log.w(TAG, "su not available: " + e.getMessage());
            return false;
        }
    }

    public void startReading() {
        if (isRunning) return;
        if (inputDevicePath == null) {
            inputDevicePath = findInputDevice();
        }

        isRunning = true;

        readThread = new Thread(() -> {
            // 尝试权限修复
            fixDevicePermissions();

            FileInputStream fis = null;
            try {
                File deviceFile = new File(inputDevicePath);
                fis = new FileInputStream(deviceFile);

                byte[] buffer = new byte[24];
                int offset = 0;

                while (isRunning) {
                    int bytesRead = fis.read(buffer, offset, 24 - offset);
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
    }

    public void stopReading() {
        isRunning = false;
        if (readThread != null) {
            readThread.interrupt();
            readThread = null;
        }
    }

    // 内部计数器
    private int notifyCounter = 0;

    private void parseInputEvent(byte[] data) {
        // struct input_event (64-bit):
        //   time: tv_sec (8) + tv_usec (8) = 16
        //   type: __u16 (2)
        //   code: __u16 (2)
        //   value: __s32 (4)

        // 小端序时间戳
        long sec = (data[0] & 0xFFL) | ((data[1] & 0xFFL) << 8) |
                   ((data[2] & 0xFFL) << 16) | ((data[3] & 0xFFL) << 24) |
                   ((data[4] & 0xFFL) << 32) | ((data[5] & 0xFFL) << 40) |
                   ((data[6] & 0xFFL) << 48) | ((data[7] & 0xFFL) << 56);

        long usec = (data[8] & 0xFFL) | ((data[9] & 0xFFL) << 8) |
                    ((data[10] & 0xFFL) << 16) | ((data[11] & 0xFFL) << 24) |
                    ((data[12] & 0xFFL) << 32) | ((data[13] & 0xFFL) << 40) |
                    ((data[14] & 0xFFL) << 48) | ((data[15] & 0xFFL) << 56);

        int type = (data[16] & 0xFF) | ((data[17] & 0xFF) << 8);
        int code = (data[18] & 0xFF) | ((data[19] & 0xFF) << 8);
        int value = (data[20] & 0xFF) | ((data[21] & 0xFF) << 8) |
                    ((data[22] & 0xFF) << 16) | ((data[23] & 0xFF) << 24);

        if (type == 0x03) { // EV_ABS
            switch (code) {
                case 0x00: rawAccX = value; accXUpdated = true; break;
                case 0x01: rawAccY = value; accYUpdated = true; break;
                case 0x02: rawAccZ = value; accZUpdated = true; break;
                case 0x03: rawGyroX = value; gyroXUpdated = true; break;
                case 0x04: rawGyroY = value; gyroYUpdated = true; break;
                case 0x05: rawGyroZ = value; gyroZUpdated = true; break;
            }

            // 在 accZ(0x02) 或 gyroZ(0x05) 更新后检查完整性
            if (code == 0x02 || code == 0x05) {
                if (accXUpdated && accYUpdated && accZUpdated &&
                    gyroXUpdated && gyroYUpdated && gyroZUpdated) {

                    lastTimestampSec = sec;
                    lastTimestampUsec = usec;

                    // 物理值转换
                    // acc: raw/8192 * 9.80665 (m/s²)  @ ±4g
                    // gyro: raw/16.4 * π/180 (rad/s) @ ±2000dps
                    float accX = (rawAccX / 8192.0f) * 9.80665f;
                    float accY = (rawAccY / 8192.0f) * 9.80665f;
                    float accZ = (rawAccZ / 8192.0f) * 9.80665f;

                    float gyroX = (rawGyroX / 16.4f) * 0.0174533f;
                    float gyroY = (rawGyroY / 16.4f) * 0.0174533f;
                    float gyroZ = (rawGyroZ / 16.4f) * 0.0174533f;

                    notifyCounter++;
                    if (notifyCounter >= notifyInterval) {
                        notifyCounter = 0;
                        if (listener != null) {
                            listener.onDataReceived(lastTimestampSec, lastTimestampUsec,
                                accX, accY, accZ, gyroX, gyroY, gyroZ);
                        }
                    }

                    accXUpdated = accYUpdated = accZUpdated = false;
                    gyroXUpdated = gyroYUpdated = gyroZUpdated = false;
                }
            }
        }
    }

    public boolean isRunning() {
        return isRunning;
    }
}
