package com.g05.dof3;

import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.Surface;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.TextView;
import android.view.KeyEvent;
import android.widget.Toast;
import android.hardware.camera2.CameraManager;
import android.Manifest;
import android.content.pm.PackageManager;

import androidx.appcompat.app.AppCompatActivity;

import com.g05.dof3.visual.VisualYawTracker;

/**
 * G05-3DOF — 直读 ICM42688P + Monado 风格 3DOF + 六面校准
 *
 * 流程：
 *   1. 首次使用需做六面加速度计校准（或点击「六面校准」）
 *   2. 校准后启动 IMU → 重力对齐 → 陀螺仪自动校准 → 姿态解算
 *   3. 面向正前方点击「校准」记录参考方向
 */
public class MainActivity extends AppCompatActivity
        implements IMUManager.IMUListener {

    private static final String TAG = "G05-3DOF";
    private static final int RC_CAMERA = 1001;

    private IMUManager imuManager;
    private Imu3Dof imu3Dof;
    private MCUNotifier mcuNotifier;
    private IMUCalibration imuCalibration;
    private VisualYawTracker visualYaw;
    private boolean visualEnabled = false;  // 视觉纠正开关
    private android.view.TextureView cameraPreview;
    private android.widget.FrameLayout layoutCameraPreview;
    private TextView tvVisualInfo;

    // UI: 主界面
    private PoseCanvasView poseCanvas;
    private TextView tvAttitude, tvStatus, tvCalibInfo;
    private Button btnToggle, btnCalibrate, btnForward, btnReset, btnDesktopToggle, btnStaticCalib, btnVisual;

    // UI: 校准界面
    private LinearLayout layoutCalibration;
    private TextView tvCalibTitle, tvCalibProgress, tvCalibPrompt, tvCalibStatus;
    private ProgressBar progressCalib;
    private Button btnCalibCollect, btnCalibSkip, btnCalibCancel;

    private boolean isRunning = false;
    private Handler uiHandler;

    private static final int UI_UPDATE_MS = 20; // 50fps
    private Runnable uiUpdateRunnable;

    // 最新四元数 (线程安全)
    private volatile float latestQw = 1.0f, latestQx = 0, latestQy = 0, latestQz = 0;
    // 调试数据
    private volatile float debugBiasX, debugBiasY, debugBiasZ;
    private volatile float debugGyroLen;
    private volatile float debugRawGx, debugRawGy, debugRawGz;
    private volatile float debugRawAx, debugRawAy, debugRawAz;
    private volatile boolean hasCalibFlag = false;

    // ── 重力对齐 ──
    private static final int GRAVITY_SAMPLES = 50;
    private int gravitySampleCount = 0;
    private float gravSumX, gravSumY, gravSumZ;
    private boolean gravityAligned = false;
    private boolean autoForward = false; // 已保存偏置时自动正前方

    // ── 视觉 yaw 修正 ──
    private float lastImuYaw = 0;
    private long lastYawCheckMs = 0;
    private static final long YAW_CHECK_MS = 1000;  // 每秒对比一次

    // ── 校准状态 ──
    private boolean inCalibrationMode = false;
    private boolean calibratingFace = false;
    private long baseRealtimeMs;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        getWindow().setFlags(
            android.view.WindowManager.LayoutParams.FLAG_FULLSCREEN,
            android.view.WindowManager.LayoutParams.FLAG_FULLSCREEN);

        setContentView(R.layout.activity_main);

        uiHandler = new Handler(Looper.getMainLooper());

        // 初始化各模块
        imuManager = new IMUManager();
        imuManager.setListener(this);

        imu3Dof = new Imu3Dof();
        imu3Dof.setAutoCalibrate(true);

        mcuNotifier = new MCUNotifier();
        mcuNotifier.init();

        imuCalibration = new IMUCalibration();

        // 视觉 yaw 修正
        CameraManager cm = (CameraManager) getSystemService(CAMERA_SERVICE);
        visualYaw = new VisualYawTracker(cm);
        visualYaw.setCallback((visYaw, delta) -> {
            // 收到视觉 yaw 增量时，对比 IMU yaw 漂移
            if (!isRunning || !gravityAligned) return;
            // 在 IMU 处理线程中执行修正
        });

        initViews();

        // 加载已有的校准数据
        hasCalibFlag = imuCalibration.load(this);
        if (!hasCalibFlag) {
            // 尝试从文件恢复（升级后 SharedPreferences 可能丢失）
            imuCalibration.loadFromFile(this);
            if (imuCalibration.hasCalibration()) {
                imuCalibration.save(this); // 写回 SharedPreferences
                hasCalibFlag = true;
            }
        }
        if (hasCalibFlag) {
            tvCalibInfo.setText("校准 ✓");
        } else {
            tvCalibInfo.setText("需六面校准");
        }
        // 加载已保存的陀螺仪偏置
        android.content.SharedPreferences prefs =
            getSharedPreferences("imu_calibration", MODE_PRIVATE);
        if (prefs.contains("gyro_bias_x")) {
            imu3Dof.setBias(prefs.getFloat("gyro_bias_x", 0),
                            prefs.getFloat("gyro_bias_y", 0),
                            prefs.getFloat("gyro_bias_z", 0));
        }

        // UI 更新循环
        uiUpdateRunnable = new Runnable() {
            @Override
            public void run() {
                if (!inCalibrationMode) {
                    poseCanvas.updateAttitude(latestQw, latestQx, latestQy, latestQz);
                    poseCanvas.setGyroDebug(debugBiasX, debugBiasY, debugBiasZ, debugGyroLen);
                    poseCanvas.setRawGyro(debugRawGx, debugRawGy, debugRawGz);
                    poseCanvas.setRawAccel(debugRawAx, debugRawAy, debugRawAz);

                    float[] euler = imu3Dof.getEulerAnglesDeg();
                    tvAttitude.setText(String.format("R:%.1f  P:%.1f  Y:%.1f  |G| %.2f",
                        euler[1], euler[0], euler[2], debugGyroLen));
                }
                uiHandler.postDelayed(this, UI_UPDATE_MS);
            }
        };
        uiHandler.post(uiUpdateRunnable);
    }

    private void initViews() {
        poseCanvas = findViewById(R.id.pose_canvas);
        tvAttitude = findViewById(R.id.tv_attitude);
        tvStatus = findViewById(R.id.tv_status);
        tvCalibInfo = findViewById(R.id.tv_calib_info);

        btnToggle = findViewById(R.id.btn_toggle);
        btnCalibrate = findViewById(R.id.btn_calibrate);
        btnForward = findViewById(R.id.btn_forward);
        btnReset = findViewById(R.id.btn_reset);
        btnDesktopToggle = findViewById(R.id.btn_desktop_toggle);
        btnStaticCalib = findViewById(R.id.btn_static_calib);
        btnVisual = findViewById(R.id.btn_visual);

        cameraPreview = findViewById(R.id.camera_preview);
        layoutCameraPreview = findViewById(R.id.layout_camera_preview);
        tvVisualInfo = findViewById(R.id.tv_visual_info);

        // 校准界面
        layoutCalibration = findViewById(R.id.layout_calibration);
        tvCalibTitle = findViewById(R.id.tv_calib_title);
        tvCalibProgress = findViewById(R.id.tv_calib_progress);
        tvCalibPrompt = findViewById(R.id.tv_calib_prompt);
        tvCalibStatus = findViewById(R.id.tv_calib_status);
        progressCalib = findViewById(R.id.progress_calib);
        btnCalibCollect = findViewById(R.id.btn_calib_collect);
        btnCalibSkip = findViewById(R.id.btn_calib_skip);
        btnCalibCancel = findViewById(R.id.btn_calib_cancel);

        btnToggle.setOnClickListener(v -> toggleIMU());
        btnCalibrate.setOnClickListener(v -> {
            if (inCalibrationMode) return;
            enterCalibrationMode();
        });
        btnForward.setOnClickListener(v -> calibrateForward());
        btnReset.setOnClickListener(v -> {
            if (!inCalibrationMode) {
                resetOrientation();
            }
        });
        btnStaticCalib.setOnClickListener(v -> {
            if (!isRunning) {
                Toast.makeText(this, "请先启动", Toast.LENGTH_SHORT).show();
                return;
            }
            imu3Dof.calibrateGyroBias();
            float[] b = imu3Dof.getBias();
            getSharedPreferences("imu_calibration", MODE_PRIVATE).edit()
                .putFloat("gyro_bias_x", b[0])
                .putFloat("gyro_bias_y", b[1])
                .putFloat("gyro_bias_z", b[2])
                .apply();
            Toast.makeText(this, "静置校准完成 ✓", Toast.LENGTH_SHORT).show();
        });

        btnVisual.setOnClickListener(v -> {
            visualEnabled = !visualEnabled;
            if (visualEnabled) {
                btnVisual.setBackgroundTintList(
                    android.content.res.ColorStateList.valueOf(0xFF4CAF50));
                layoutCameraPreview.setVisibility(View.VISIBLE);
                // 启动摄像头（需要权限）
                if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
                    visualYaw.start();
                } else {
                    requestPermissions(new String[]{Manifest.permission.CAMERA}, RC_CAMERA);
                }
                Toast.makeText(this, "视觉纠正已开启", Toast.LENGTH_SHORT).show();
            } else {
                btnVisual.setBackgroundTintList(
                    android.content.res.ColorStateList.valueOf(0xFF666666));
                layoutCameraPreview.setVisibility(View.GONE);
                visualYaw.stop();
                Toast.makeText(this, "视觉纠正已关闭", Toast.LENGTH_SHORT).show();
            }
        });

        // 摄像头预览 SurfaceTexture 监听
        cameraPreview.setSurfaceTextureListener(new android.view.TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(android.graphics.SurfaceTexture st, int w, int h) {
                visualYaw.setPreviewSurface(new Surface(st));
            }
            @Override public void onSurfaceTextureSizeChanged(android.graphics.SurfaceTexture st, int w, int h) {}
            @Override public boolean onSurfaceTextureDestroyed(android.graphics.SurfaceTexture st) {
                visualYaw.setPreviewSurface(null);
                return true;
            }
            @Override public void onSurfaceTextureUpdated(android.graphics.SurfaceTexture st) {}
        });

        btnDesktopToggle.setOnClickListener(v -> {
            boolean show = !poseCanvas.isDesktopOnly();
            poseCanvas.setDesktopOnly(show);
            btnDesktopToggle.setBackgroundTintList(
                android.content.res.ColorStateList.valueOf(show ? 0xFF4488FF : 0x66444444));
            // 隐藏/显示底部 UI
            View bottomBar = findViewById(R.id.bottom_bar);
            View calibOverlay = findViewById(R.id.layout_calibration);
            if (bottomBar != null) bottomBar.setVisibility(show ? View.GONE : View.VISIBLE);
            if (calibOverlay != null && calibOverlay.getVisibility() == View.GONE)
                calibOverlay.setVisibility(View.GONE);
        });

        // 校准按钮
        btnCalibCollect.setOnClickListener(v -> toggleFaceCollection());

        btnCalibSkip.setOnClickListener(v -> {
            if (!imuCalibration.isCollecting()) return;
            Toast.makeText(this, "跳过面 " + (imuCalibration.getCurrentFace() + 1), Toast.LENGTH_SHORT).show();
            advanceToNextFace();
        });

        btnCalibCancel.setOnClickListener(v -> exitCalibrationMode());
    }

    // ── 校准模式 ──

    private void enterCalibrationMode() {
        if (isRunning) stopIMU();

        inCalibrationMode = true;
        calibratingFace = false;
        layoutCalibration.setVisibility(View.VISIBLE);
        btnCalibrate.setEnabled(false);

        imuCalibration.startCalibration();
        updateCalibrationUI();

        // 启动 IMU
        mcuNotifier.notifyStart();
        uiHandler.postDelayed(() -> {
            imuManager.startReading();
            tvCalibTitle.setText("加速度计六面校准");
            tvCalibStatus.setText("请保持静止，准备采集...");
            tvCalibStatus.setTextColor(0xFFFFA500);
        }, 1000);
    }

    private void exitCalibrationMode() {
        inCalibrationMode = false;
        calibratingFace = false;
        imuManager.stopReading();
        mcuNotifier.notifyStop();
        layoutCalibration.setVisibility(View.GONE);
        btnCalibrate.setEnabled(true);
    }

    private void toggleFaceCollection() {
        if (calibratingFace) {
            // 强制停止采集
            calibratingFace = false;
            advanceToNextFace();
        } else {
            // 开始采集当前面
            calibratingFace = true;
            btnCalibCollect.setText("采集器中... 等待完成");
            btnCalibCollect.setEnabled(false);
            tvCalibStatus.setText("请保持眼镜完全静止...");
            tvCalibStatus.setTextColor(0xFFFFA500);
        }
    }

    private void advanceToNextFace() {
        boolean hasMore = imuCalibration.nextFace();
        calibratingFace = false;
        btnCalibCollect.setText("开始采集此面");
        btnCalibCollect.setEnabled(true);

        if (hasMore) {
            updateCalibrationUI();
        } else {
            // 校准完成
            finishCalibration();
        }
    }

    private void updateCalibrationUI() {
        int face = imuCalibration.getCurrentFace();
        int total = imuCalibration.getTotalFaces();
        tvCalibProgress.setText("面 " + (face + 1) + " / " + total);
        tvCalibPrompt.setText(imuCalibration.getCurrentFacePrompt());
        progressCalib.setProgress(0);
        btnCalibCollect.setEnabled(true);
        btnCalibCollect.setText("开始采集此面");
        calibratingFace = false;
    }

    private void finishCalibration() {
        calibratingFace = false;
        imuManager.stopReading();
        mcuNotifier.notifyStop();

        if (imuCalibration.isCalibrationComplete()) {
            imuCalibration.save(this);
            hasCalibFlag = true;

            String summary = imuCalibration.getResultSummary();
            tvCalibTitle.setText("校准完成 ✓");
            tvCalibStatus.setText(summary);
            tvCalibStatus.setTextColor(0xFF4CAF50);
            tvCalibProgress.setText("6/6");
            tvCalibPrompt.setText("校准数据已保存");
            btnCalibCollect.setVisibility(View.GONE);
            btnCalibSkip.setVisibility(View.GONE);
            btnCalibCancel.setText("完成");

            tvCalibInfo.setText("校准 ✓");
            Toast.makeText(this, "六面校准完成 ✓", Toast.LENGTH_LONG).show();
            Log.d(TAG, summary);
        } else {
            tvCalibStatus.setText("校准失败，请重试");
            tvCalibStatus.setTextColor(0xFFF44336);
        }
    }

    // ── 运行模式 ──

    @Override
    public void onRequestPermissionsResult(int code, String[] perms, int[] grants) {
        super.onRequestPermissionsResult(code, perms, grants);
        if (code == RC_CAMERA && grants.length > 0 && grants[0] == PackageManager.PERMISSION_GRANTED) {
            if (visualEnabled) visualYaw.start();
        }
    }

    private void toggleIMU() {
        if (inCalibrationMode) return;
        if (isRunning) stopIMU(); else startIMU();
    }

    private void startIMU() {
        if (!hasCalibFlag) {
            Toast.makeText(this, "请先做六面校准 (点击「校准」按钮)", Toast.LENGTH_LONG).show();
            return;
        }

        btnToggle.setEnabled(false);
        tvStatus.setText("正在启动 IMU...");
        tvStatus.setTextColor(0xFFFFA500);

        gravitySampleCount = 0;
        gravSumX = gravSumY = gravSumZ = 0;
        gravityAligned = false;
        // 不清除已加载的偏置，避免重新校准
        imu3Dof.resetWithoutBias();

        // 如有已保存偏置，启动后自动完成正前方
        android.content.SharedPreferences prefs =
            getSharedPreferences("imu_calibration", MODE_PRIVATE);
        autoForward = prefs.contains("gyro_bias_x");
        baseRealtimeMs = System.currentTimeMillis();

        mcuNotifier.notifyStart();

        uiHandler.postDelayed(() -> {
            imuManager.startReading();
            // 摄像头仅在视觉纠正开启时才启动，避免干扰 IMU 时序
            lastImuYaw = 0;
            lastYawCheckMs = 0;
            isRunning = true;
            btnToggle.setText("停止");
            btnToggle.setBackgroundTintList(
                android.content.res.ColorStateList.valueOf(0xFFF44336));
            btnToggle.setEnabled(true);
            poseCanvas.setCalibrationGuide(true);
            tvStatus.setText("校准中...陀螺仪 0%");
            tvStatus.setTextColor(0xFFFFA500);
            Log.d(TAG, "IMU + Monado 3DOF started");
        }, 1000);
    }

    private void stopIMU() {
        imuManager.stopReading();
        try { visualYaw.stop(); } catch (Exception e) { Log.w(TAG, "vis stop err", e); }
        isRunning = false;
        mcuNotifier.notifyStop();

        btnToggle.setText("启动");
        btnToggle.setBackgroundTintList(
            android.content.res.ColorStateList.valueOf(0xFF4CAF50));
        tvStatus.setText("已停止");
        tvStatus.setTextColor(0xFF888888);
    }

    /** 归一化角度差到 [-180, 180] */
    private float normalizeAngle(float deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    // ── 正前方校准 ──
    private void calibrateForward() {
        if (!isRunning) {
            Toast.makeText(this, "请先启动 IMU", Toast.LENGTH_SHORT).show();
            return;
        }
        if (!gravityAligned) {
            Toast.makeText(this, "等待重力对齐完成", Toast.LENGTH_SHORT).show();
            return;
        }

        // 运行时陀螺仪偏置重校准
        imu3Dof.calibrateGyroBias();

        poseCanvas.setCalibrationGuide(false);
        poseCanvas.calibrateForward();
        tvStatus.setText("运行中 ✓");
        tvStatus.setTextColor(0xFF4CAF50);
        Toast.makeText(this, "正前方已记录", Toast.LENGTH_SHORT).show();
        Log.d(TAG, "Forward calibrated, gyro bias recalibrated");
    }

    private void resetOrientation() {
        poseCanvas.resetCalibration();
        imu3Dof.reset();
        gravityAligned = false;
        gravitySampleCount = 0;
        Toast.makeText(this, "已重置", Toast.LENGTH_SHORT).show();
    }

    // ── IMUListener ──

    @Override
    public void onImuData(long sec, long usec,
                           float accX, float accY, float accZ,
                           float gyroX, float gyroY, float gyroZ,
                           int rawAccX, int rawAccY, int rawAccZ,
                           int rawGyroX, int rawGyroY, int rawGyroZ) {

        // ── 校准模式：收集原始数据 ──
        if (inCalibrationMode && imuCalibration.isCollecting()) {
            if (calibratingFace) {
                imuCalibration.addSample(rawAccX, rawAccY, rawAccZ);
                int samples = imuCalibration.getCurrentSamples();
                tvCalibStatus.post(() -> {
                    progressCalib.setProgress(
                        samples * 100 / 30); // SAMPLES_PER_FACE = 30
                    tvCalibStatus.setText("采集中... " + samples + "/30");
                });

                if (imuCalibration.isCurrentFaceComplete()) {
                    calibratingFace = false;
                    tvCalibStatus.post(() -> {
                        tvCalibStatus.setText("面 " + (imuCalibration.getCurrentFace() + 1) + " 完成 ✓");
                        tvCalibStatus.setTextColor(0xFF4CAF50);
                    });
                    uiHandler.postDelayed(this::advanceToNextFace, 500);
                }
            }
            return;
        }

        // ── 校准模式下不处理姿态 ──
        if (inCalibrationMode) return;

        // ── 正常工作模式 ──
        // 应用加速度计校准
        float[] calibAcc = new float[3];
        imuCalibration.correctToPhysical(rawAccX, rawAccY, rawAccZ, calibAcc);
        float cax = calibAcc[0], cay = calibAcc[1], caz = calibAcc[2];

        // 调试数据：原始值 = 去偏后值 + 偏置
        debugRawGx = gyroX;
        debugRawGy = gyroY;
        debugRawGz = gyroZ;
        debugRawAx = cax;
        debugRawAy = cay;
        debugRawAz = caz;

        // ── 重力对齐 ──
        if (!gravityAligned) {
            gravSumX += cax;
            gravSumY += cay;
            gravSumZ += caz;
            gravitySampleCount++;

            if (gravitySampleCount >= GRAVITY_SAMPLES) {
                float avgX = gravSumX / GRAVITY_SAMPLES;
                float avgY = gravSumY / GRAVITY_SAMPLES;
                float avgZ = gravSumZ / GRAVITY_SAMPLES;
                float[] bodyGrav = new float[3];
                imuCalibration.applyRotationMatrix(avgX, avgY, avgZ, bodyGrav);
                imu3Dof.initFromGravity(-bodyGrav[1], bodyGrav[2], -bodyGrav[0]);
                gravityAligned = true;

                uiHandler.post(() -> {
                    tvStatus.setText("重力对齐完成");
                    tvStatus.setTextColor(0xFF4CAF50);
                });

                // 自动正前方
                if (autoForward) {
                    uiHandler.postDelayed(() -> {
                        calibrateForward();
                        autoForward = false;
                    }, 300);
                }
                Log.d(TAG, String.format("Gravity aligned: (%.3f, %.3f, %.3f) len=%.3f",
                    avgX, avgY, avgZ, (float)Math.sqrt(avgX*avgX + avgY*avgY + avgZ*avgZ)));
            }
            updateCalibUIStatus();
            return;
        }

        // ── 用校准矩阵旋转到体坐标系 ──
        long elapsedMs = System.currentTimeMillis() - baseRealtimeMs;
        long timestampNs = elapsedMs * 1_000_000L;

        float[] bodyAcc = new float[3], bodyGyro = new float[3];
        imuCalibration.applyRotationMatrix(cax, cay, caz, bodyAcc);
        imuCalibration.applyRotationMatrix(gyroX, gyroY, gyroZ, bodyGyro);

        // (-bodyY, bodyZ, -bodyX)
        imu3Dof.update(timestampNs,
            -bodyAcc[1], bodyAcc[2], -bodyAcc[0],
            -bodyGyro[1], bodyGyro[2], -bodyGyro[0]);

        float[] q = imu3Dof.getQuaternion();
        // 数据已通过硬编码映射 (Z,X,-Y) 输入 Imu3Dof，输出即体坐标系
        // 残余轴间耦合由重力修正纠正，不再做二次旋转
        latestQw = q[0];
        latestQx = q[1];
        latestQy = q[2];
        latestQz = q[3];

        float[] biased = imu3Dof.getLastBiasedGyro();
        debugBiasX = biased[0];
        debugBiasY = biased[1];
        debugBiasZ = biased[2];
        debugGyroLen = imu3Dof.getGyroBiasedLength();

        // ── 视觉 yaw 修正：每秒对比 IMU yaw vs 视觉 yaw ──
        long nowMs = System.currentTimeMillis();
        if (gravityAligned && visualEnabled && visualYaw.isRunning() && lastYawCheckMs > 0
                && nowMs - lastYawCheckMs >= YAW_CHECK_MS) {
            // 从四元数提取 yaw (绕垂直轴旋转)
            float imuYaw = (float)Math.toDegrees(Math.atan2(
                2*(q[0]*q[3] + q[1]*q[2]),
                1 - 2*(q[2]*q[2] + q[3]*q[3])));

            // 对比两次 IMU yaw 差异 vs 视觉 yaw 增量
            float imuDelta = normalizeAngle(imuYaw - lastImuYaw);
            float visDelta = visualYaw.queryYawDelta();

            if (Math.abs(visDelta) > 0.05f) { // 视觉有足够信号
                float drift = visDelta - imuDelta;
                tvVisualInfo.post(() -> tvVisualInfo.setText(
                    String.format("vis:%.1f° dr:%.1f°", visDelta, drift)));
                // 漂移率校正（累计误差也能逐渐拉回）
                if (Math.abs(drift) > 0.15f) {
                    float correction = drift * 0.3f;
                    imu3Dof.adjustYawBias(correction);
                }
            }

            lastImuYaw = imuYaw;
            lastYawCheckMs = nowMs;
        } else if (lastYawCheckMs == 0) {
            lastImuYaw = (float)Math.toDegrees(Math.atan2(
                2*(q[0]*q[3] + q[1]*q[2]),
                1 - 2*(q[2]*q[2] + q[3]*q[3])));
            lastYawCheckMs = nowMs;
        }

        updateCalibUIStatus();
    }

    private void updateCalibUIStatus() {
        if (imu3Dof.isCalibrating()) {
            int pct = imu3Dof.getCalibrationProgress();
            String status = "陀螺仪自动校准 " + pct + "%";
            uiHandler.post(() -> {
                tvStatus.setText(status);
                tvStatus.setTextColor(0xFFFFA500);
            });
        } else {
            // 校准完成时保存偏置
            float[] b = imu3Dof.getBias();
            getSharedPreferences("imu_calibration", MODE_PRIVATE).edit()
                .putFloat("gyro_bias_x", b[0])
                .putFloat("gyro_bias_y", b[1])
                .putFloat("gyro_bias_z", b[2])
                .apply();
            if (gravityAligned && !poseCanvas.isCalibrated()) {
                uiHandler.post(() -> {
                    tvStatus.setText("就绪 — 面向正前方点击校准");
                    tvStatus.setTextColor(0xFF4CAF50);
                });
            }
        }
    }

    @Override
    public void onError(String error) {
        Log.e(TAG, "IMU Error: " + error);
        uiHandler.post(() -> {
            tvStatus.setText("错误: " + error);
            tvStatus.setTextColor(0xFFF44336);
            Toast.makeText(MainActivity.this, error, Toast.LENGTH_LONG).show();
        });
    }

    @Override
    public boolean onKeyDown(int keyCode, KeyEvent event) {
        if (keyCode == KeyEvent.KEYCODE_DPAD_LEFT) {
            calibrateForward();
            return true;
        }
        if (keyCode == KeyEvent.KEYCODE_DPAD_RIGHT) {
            if (btnStaticCalib != null) btnStaticCalib.performClick();
            return true;
        }
        return super.onKeyDown(keyCode, event);
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        uiHandler.removeCallbacks(uiUpdateRunnable);
        stopIMU();
    }
}
