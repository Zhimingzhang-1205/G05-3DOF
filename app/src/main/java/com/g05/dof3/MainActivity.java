package com.g05.dof3;

import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.View;
import android.widget.Button;
import android.widget.TextView;
import android.widget.Toast;

import androidx.appcompat.app.AppCompatActivity;

/**
 * G05-3DOF 姿态解算 Demo
 *
 * 功能：
 * 1. 从 icm42688p IMU 传感器读取加速度+陀螺仪
 * 2. Monado 风格 3DOF 姿态融合（条件性重力修正）
 * 3. 支持"校准正前方"——记录当前方向为参考
 * 4. 可视化显示：无论眼镜怎么转，红色瞄准点始终指向原方向
 * 5. 陀螺仪启动时自动偏置校准 + 运行时手动触发
 */
public class MainActivity extends AppCompatActivity
        implements IMUManager.IMUListener {

    private static final String TAG = "G05-3DOF";

    // IMU 管理
    private IMUManager imuManager;

    // 3DOF 姿态解算器（Monado 风格）
    private Imu3Dof imu3dof;

    // UI
    private PoseCanvasView poseCanvas;
    private TextView tvAttitude, tvStatus;
    private Button btnToggle, btnCalibrate, btnReset;

    // 状态
    private boolean isRunning = false;

    // Handler for UI updates
    private Handler uiHandler;

    // UI 更新速率 (受 IMU 200Hz 约束, UI 50fps 足够)
    private static final int UI_UPDATE_MS = 20; // 50fps

    private Runnable uiUpdateRunnable;

    // 最近一次的姿态数据 (线程安全)
    private volatile float latestRoll = 0.0f;
    private volatile float latestPitch = 0.0f;
    private volatile float latestYaw = 0.0f;

    // 最近一次的四元数（用于 PoseCanvasView 的参考方向计算）
    private volatile float latestQw = 1.0f, latestQx = 0, latestQy = 0, latestQz = 0;

    // 原始陀螺仪数据（方向检测用）
    private volatile float rawGx, rawGy, rawGz;
    // 原始加速度数据（方向检测用）
    private volatile float rawAx, rawAy, rawAz;

    // 数据显示更新间隔
    private int dataCounter = 0;
    private static final int DATA_UPDATE_INTERVAL = 3; // 每3帧更新文字

    // 重力对齐状态
    private boolean gravityAligned = false;
    private int gravityAlignCount = 0;
    private static final int GRAVITY_ALIGN_SAMPLES = 10;
    private float gravSumAx, gravSumAy, gravSumAz;

    // 日志计数（方向检测用）
    private int dirLogCounter = 0;
    private static final int DIR_LOG_INTERVAL = 10; // 每10帧打印一次

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        // Full screen
        getWindow().setFlags(
            android.view.WindowManager.LayoutParams.FLAG_FULLSCREEN,
            android.view.WindowManager.LayoutParams.FLAG_FULLSCREEN
        );

        setContentView(R.layout.activity_main);

        uiHandler = new Handler(Looper.getMainLooper());

        // 初始化 IMU 管理器（使用 Android Sensor API）
        imuManager = new IMUManager();
        imuManager.init(this);
        imuManager.setListener(this);
        imuManager.setNotifyInterval(1); // 每帧都通知

        // 初始化 3DOF 姿态解算器（Monado 风格）
        imu3dof = new Imu3Dof();
        imu3dof.setAutoCalibrate(true);

        // 初始化 UI
        initViews();

        // 启动UI更新循环
        uiUpdateRunnable = new Runnable() {
            @Override
            public void run() {
                updatePoseDisplay();
                uiHandler.postDelayed(this, UI_UPDATE_MS);
            }
        };
        uiHandler.post(uiUpdateRunnable);
    }

    private void initViews() {
        poseCanvas = findViewById(R.id.pose_canvas);
        tvAttitude = findViewById(R.id.tv_attitude);
        tvStatus = findViewById(R.id.tv_status);

        btnToggle = findViewById(R.id.btn_toggle);
        btnCalibrate = findViewById(R.id.btn_calibrate);
        btnReset = findViewById(R.id.btn_reset);

        btnToggle.setOnClickListener(v -> toggleIMU());
        btnCalibrate.setOnClickListener(v -> calibrateForward());
        btnReset.setOnClickListener(v -> resetAll());
    }

    private void toggleIMU() {
        if (isRunning) {
            stopIMU();
        } else {
            startIMU();
        }
    }

    private void startIMU() {
        // 开启 IMU 硬件
        imuManager.enableDevice();
        imuManager.setAccelFS(4);
        imuManager.setAccelHz(200);
        imuManager.setGyroFS(2000);
        imuManager.setGyroHz(200);

        // 重置姿态解算器（重新校准陀螺仪偏置）
        imu3dof.reset();

        imuManager.startReading();
        isRunning = true;

        btnToggle.setText("停止");
        btnToggle.setBackgroundTintList(
            android.content.res.ColorStateList.valueOf(0xFFF44336));
        tvStatus.setText("运行中");
        tvStatus.setTextColor(0xFF4CAF50);

        Log.d(TAG, "IMU started");
    }

    private void stopIMU() {
        imuManager.stopReading();
        imuManager.disableDevice();
        isRunning = false;
        gravityAligned = false;
        gravityAlignCount = 0;
        gravSumAx = gravSumAy = gravSumAz = 0;

        btnToggle.setText("启动");
        btnToggle.setBackgroundTintList(
            android.content.res.ColorStateList.valueOf(0xFF4CAF50));
        tvStatus.setText("已停止");
        tvStatus.setTextColor(0xFF888888);

        Log.d(TAG, "IMU stopped");
    }

    /**
     * 校准当前方向为"正前方"
     */
    private void calibrateForward() {
        if (!isRunning) {
            Toast.makeText(this, "请先启动 IMU", Toast.LENGTH_SHORT).show();
            return;
        }

        // 检查是否已完成陀螺仪校准
        if (!imu3dof.isCalibrationComplete()) {
            Toast.makeText(this, "等待陀螺仪校准完成...", Toast.LENGTH_SHORT).show();
            return;
        }

        // 退出校准引导，取当前姿态作为参考
        poseCanvas.setCalibrationGuide(false);
        poseCanvas.calibrateForward();
        tvStatus.setText("运行中");
        tvStatus.setTextColor(0xFF4CAF50);
        Toast.makeText(this, "校准成功 ✓ 正前方已记录", Toast.LENGTH_SHORT).show();

        Log.d(TAG, "Forward calibrated: Roll=" + latestRoll +
            " Pitch=" + latestPitch + " Yaw=" + latestYaw);
    }

    /**
     * 重置所有状态
     */
    private void resetAll() {
        if (isRunning) {
            // 重新校准陀螺仪
            imu3dof.reset();
            imu3dof.setAutoCalibrate(true);
        }
        poseCanvas.resetCalibration();
        Toast.makeText(this, "已重置", Toast.LENGTH_SHORT).show();
    }

    /**
     * UI 更新 (每 20ms)
     */
    private void updatePoseDisplay() {
        // 从 volatile 读取最新四元数, 更新画布
        poseCanvas.updateAttitude(latestQw, latestQx, latestQy, latestQz);
        poseCanvas.setRawGyro(rawGx, rawGy, rawGz);
        poseCanvas.setRawAccel(rawAx, rawAy, rawAz);

        // 更新陀螺仪调试数据
        float[] bias = imu3dof.getBias();
        poseCanvas.setGyroDebug(bias[0], bias[1], bias[2], imu3dof.getGyroBiasedLength());

        // 更新文字显示 (降低频率)
        dataCounter++;
        if (dataCounter >= DATA_UPDATE_INTERVAL) {
            dataCounter = 0;

            String attText = String.format(
                "Roll: %+.1f°  Pitch: %+.1f°  Yaw: %+.1f°",
                latestRoll, latestPitch, latestYaw);

            String calibMark = poseCanvas.isCalibrated() ? " ●" : " ○";
            tvAttitude.setText(attText + calibMark);
        }

        // 校准中的状态提示
        if (isRunning) {
            if (imu3dof.isCalibrating()) {
                int progress = imu3dof.getCalibrationProgress();
                tvStatus.setText("陀螺仪校准 " + progress + "%");
                tvStatus.setTextColor(0xFFFFA500);
            } else {
                tvStatus.setText("运行中");
                tvStatus.setTextColor(0xFF4CAF50);
            }
        }
    }

    // =====================
    // IMU 数据回调 (工作线程)
    // =====================

    @Override
    public void onDataReceived(long sec, long usec,
                               float accX, float accY, float accZ,
                               float gyroX, float gyroY, float gyroZ) {

        // 始终保存原始传感器数据（UI 方向检测显示用）
        rawGx = gyroX;
        rawGy = gyroY;
        rawGz = gyroZ;
        rawAx = accX;
        rawAy = accY;
        rawAz = accZ;

        // ── 重力对齐阶段：采集前 N 帧加速度均值 ──
        if (!gravityAligned) {
            gravSumAx += accX;
            gravSumAy += accY;
            gravSumAz += accZ;
            gravityAlignCount++;

            if (gravityAlignCount >= GRAVITY_ALIGN_SAMPLES) {
                float avgAx = gravSumAx / GRAVITY_ALIGN_SAMPLES;
                float avgAy = gravSumAy / GRAVITY_ALIGN_SAMPLES;
                float avgAz = gravSumAz / GRAVITY_ALIGN_SAMPLES;

                imu3dof.initFromGravity(avgAx, avgAy, avgAz);
                gravityAligned = true;

                Log.d(TAG, String.format("Gravity aligned: g=(%.2f, %.2f, %.2f)",
                    avgAx, avgAy, avgAz));
                Log.d(TAG, "========================================");
                Log.d(TAG, "【方向检测】请分别朝上下左右转头");
                Log.d(TAG, "观察下方日志中哪些轴值在变化");
                Log.d(TAG, "========================================");

                // 进入校准引导模式
                runOnUiThread(() -> {
                    poseCanvas.setCalibrationGuide(true);
                    tvStatus.setText("请转头观察方向");
                    tvStatus.setTextColor(0xFFFFA500);
                });

                // 设置方向日志回调
                poseCanvas.setDirectionLogger((gx, gy, gz, pitch, yaw) -> {
                    dirLogCounter++;
                    if (dirLogCounter >= DIR_LOG_INTERVAL) {
                        dirLogCounter = 0;
                        float gyroMag = (float) Math.sqrt(gx*gx + gy*gy + gz*gz);
                        if (gyroMag > 0.05f) { // 有动作时才打印
                            Log.d(TAG, String.format("[方向] GYRO: X=%+.3f Y=%+.3f Z=%+.3f  |  PITCH=%+.1f YAW=%+.1f",
                                gx, gy, gz, pitch, yaw));
                        }
                    }
                });
            }
            return; // 对齐中不更新姿态
        }

        // 转换为纳秒时间戳
        long timestampNs = sec * 1_000_000_000L + usec * 1000L;

        // 送入 Monado 风格 3DOF 融合器
        imu3dof.update(timestampNs, accX, accY, accZ, gyroX, gyroY, gyroZ);

        // 读取当前姿态（欧拉角 + 四元数）
        float[] euler = imu3dof.getEulerAnglesDeg();
        latestRoll = euler[0];
        latestPitch = euler[1];
        latestYaw = euler[2];

        float[] quat = imu3dof.getQuaternion();
        latestQw = quat[0];
        latestQx = quat[1];
        latestQy = quat[2];
        latestQz = quat[3];
    }

    @Override
    public void onError(String error) {
        Log.e(TAG, "IMU Error: " + error);
        uiHandler.post(() -> {
            tvStatus.setText("错误");
            tvStatus.setTextColor(0xFFF44336);
            Toast.makeText(MainActivity.this, "IMU: " + error, Toast.LENGTH_LONG).show();
        });
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        uiHandler.removeCallbacks(uiUpdateRunnable);
        stopIMU();
    }
}
