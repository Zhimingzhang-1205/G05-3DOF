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
 * G05-3DOF 姿态解算 Demo — 使用 Android 系统融合四元数
 *
 * 直接用 TYPE_ROTATION_VECTOR 的系统融合结果，
 * 无需轴交换/重力对齐/偏置校准/重力修正
 */
public class MainActivity extends AppCompatActivity
        implements IMUManager.RotationVectorListener {

    private static final String TAG = "G05-3DOF";

    private IMUManager imuManager;

    // UI
    private PoseCanvasView poseCanvas;
    private TextView tvAttitude, tvStatus;
    private Button btnToggle, btnCalibrate, btnReset;

    private boolean isRunning = false;
    private Handler uiHandler;

    private static final int UI_UPDATE_MS = 20; // 50fps
    private Runnable uiUpdateRunnable;

    // 最近一次的四元数 (线程安全)
    private volatile float latestQw = 1.0f, latestQx = 0, latestQy = 0, latestQz = 0;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        getWindow().setFlags(
            android.view.WindowManager.LayoutParams.FLAG_FULLSCREEN,
            android.view.WindowManager.LayoutParams.FLAG_FULLSCREEN);

        setContentView(R.layout.activity_main);

        uiHandler = new Handler(Looper.getMainLooper());

        // IMU 管理器（系统融合四元数）
        imuManager = new IMUManager();
        imuManager.init(this);
        imuManager.setListener(this);

        initViews();

        // UI 更新循环
        uiUpdateRunnable = new Runnable() {
            @Override
            public void run() {
                poseCanvas.updateAttitude(latestQw, latestQx, latestQy, latestQz);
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
        if (!imuManager.isRotationVectorAvailable()) {
            Toast.makeText(this, "设备不支持旋转矢量传感器", Toast.LENGTH_LONG).show();
            return;
        }
        imuManager.startReading();
        isRunning = true;

        btnToggle.setText("停止");
        btnToggle.setBackgroundTintList(
            android.content.res.ColorStateList.valueOf(0xFFF44336));

        // 进入方向引导模式
        poseCanvas.setCalibrationGuide(true);
        tvStatus.setText("请转头观察方向");
        tvStatus.setTextColor(0xFFFFA500);
        poseCanvas.setDirectionLogger((gx, gy, gz, pitch, yaw) -> {}); // 空日志

        Log.d(TAG, "Rotation vector fusion started");
    }

    private void stopIMU() {
        imuManager.stopReading();
        isRunning = false;

        btnToggle.setText("启动");
        btnToggle.setBackgroundTintList(
            android.content.res.ColorStateList.valueOf(0xFF4CAF50));
        tvStatus.setText("已停止");
        tvStatus.setTextColor(0xFF888888);

        Log.d(TAG, "Stopped");
    }

    private void calibrateForward() {
        if (!isRunning) {
            Toast.makeText(this, "请先启动", Toast.LENGTH_SHORT).show();
            return;
        }

        poseCanvas.setCalibrationGuide(false);
        poseCanvas.calibrateForward();
        tvStatus.setText("运行中");
        tvStatus.setTextColor(0xFF4CAF50);
        Toast.makeText(this, "校准成功 ✓ 正前方已记录", Toast.LENGTH_SHORT).show();

        Log.d(TAG, "Forward calibrated");
    }

    private void resetAll() {
        poseCanvas.resetCalibration();
        Toast.makeText(this, "已重置", Toast.LENGTH_SHORT).show();
    }

    // =====================
    // RotationVectorListener
    // =====================

    @Override
    public void onRotationVector(long sec, long usec,
                                  float qw, float qx, float qy, float qz) {
        latestQw = qw;
        latestQx = qx;
        latestQy = qy;
        latestQz = qz;
    }

    @Override
    public void onError(String error) {
        Log.e(TAG, "IMU Error: " + error);
        uiHandler.post(() -> {
            tvStatus.setText("错误");
            tvStatus.setTextColor(0xFFF44336);
            Toast.makeText(MainActivity.this, error, Toast.LENGTH_LONG).show();
        });
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        uiHandler.removeCallbacks(uiUpdateRunnable);
        stopIMU();
    }
}
