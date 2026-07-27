package com.g05.dof3;

import android.content.Context;
import android.graphics.*;
import android.view.View;

/**
 * 3DOF 姿态可视化画布
 *
 * 逻辑:
 * 1. 点击"校准正前方"时记录当前姿态四元数为参考
 * 2. 屏幕上的固定点/十字线表示"正前方"方向
 * 3. 眼镜转动时，根据相对姿态更新点的位置
 * 4. 始终显示"正前方"应该在的位置
 */
public class PoseCanvasView extends View {

    private Paint gridPaint, axisPaint, targetPaint, infoPaint, horizonPaint;

    // 当前姿态 (来自 Madgwick AHRS)
    private float rollDeg = 0.0f;   // 左右倾斜
    private float pitchDeg = 0.0f;  // 俯仰
    private float yawDeg = 0.0f;    // 偏航

    // 陀螺仪偏置 (调试用)
    private float biasX, biasY, biasZ;
    private float gyroBiasedLen;    // 去偏后角速度长度

    // 校准参考
    private boolean calibrated = false;
    private float refRoll = 0.0f;
    private float refPitch = 0.0f;
    private float refYaw = 0.0f;

    // 目标屏幕位置 (经姿态补偿后)
    private float targetX, targetY;

    // 显示模式
    private boolean showDebug = true;

    public PoseCanvasView(Context context) {
        super(context);
        initPaints();
    }

    public PoseCanvasView(Context context, android.util.AttributeSet attrs) {
        super(context, attrs);
        initPaints();
    }

    public PoseCanvasView(Context context, android.util.AttributeSet attrs, int defStyleAttr) {
        super(context, attrs, defStyleAttr);
        initPaints();
    }

    private void initPaints() {
        gridPaint = new Paint();
        gridPaint.setColor(0x33FFFFFF);
        gridPaint.setStyle(Paint.Style.STROKE);
        gridPaint.setStrokeWidth(1);
        gridPaint.setAntiAlias(true);

        axisPaint = new Paint();
        axisPaint.setColor(0x88FFFFFF);
        axisPaint.setStyle(Paint.Style.STROKE);
        axisPaint.setStrokeWidth(2);
        axisPaint.setAntiAlias(true);

        targetPaint = new Paint();
        targetPaint.setColor(0xFFFF4444);
        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setAntiAlias(true);

        infoPaint = new Paint();
        infoPaint.setColor(0xFFFFFFFF);
        infoPaint.setTextSize(18);
        infoPaint.setAntiAlias(true);
        infoPaint.setFakeBoldText(true);

        horizonPaint = new Paint();
        horizonPaint.setColor(0x8844FF44);
        horizonPaint.setStyle(Paint.Style.STROKE);
        horizonPaint.setStrokeWidth(3);
        horizonPaint.setAntiAlias(true);
    }

    /**
     * 更新姿态数据 (由 UI 线程调用)
     */
    public void updateAttitude(float rollDeg, float pitchDeg, float yawDeg) {
        this.rollDeg = rollDeg;
        this.pitchDeg = pitchDeg;
        this.yawDeg = yawDeg;

        calculateTargetPosition();
        postInvalidate();
    }

    /**
     * 更新陀螺仪调试数据
     */
    public void setGyroDebug(float biasX, float biasY, float biasZ, float gyroBiasedLen) {
        this.biasX = biasX;
        this.biasY = biasY;
        this.biasZ = biasZ;
        this.gyroBiasedLen = gyroBiasedLen;
    }

    /**
     * 校准当前方向为"正前方"
     */
    public void calibrateForward() {
        refRoll = rollDeg;
        refPitch = pitchDeg;
        refYaw = yawDeg;
        calibrated = true;
        calculateTargetPosition();
        postInvalidate();
    }

    /**
     * 重置校准
     */
    public void resetCalibration() {
        calibrated = false;
        refRoll = 0;
        refPitch = 0;
        refYaw = 0;
        calculateTargetPosition();
        postInvalidate();
    }

    private void calculateTargetPosition() {
        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;

        if (!calibrated) {
            targetX = cx;
            targetY = cy;
            return;
        }

        // 相对姿态角 (当前 - 参考)
        float deltaYaw = yawDeg - refYaw;
        float deltaPitch = pitchDeg - refPitch;

        // 将角度偏移映射到屏幕坐标
        // 假设 1° = 8px 的屏幕偏移 (视场角相关, 可调)
        float sensitivity = 8.0f;

        // Yaw 影响水平位置 (左右转头)
        // Pitch 影响垂直位置 (上下点头)
        targetX = cx - deltaYaw * sensitivity;
        targetY = cy + deltaPitch * sensitivity;

        // 限制在屏幕范围内
        float radius = Math.min(getWidth(), getHeight()) * 0.4f;
        float dx = targetX - cx;
        float dy = targetY - cy;
        float dist = (float) Math.sqrt(dx * dx + dy * dy);
        if (dist > radius) {
            targetX = cx + dx / dist * radius;
            targetY = cy + dy / dist * radius;
        }
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);

        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;

        drawGrid(canvas, cx, cy);
        drawHorizon(canvas, cx, cy);
        drawTarget(canvas);
        drawInfoText(canvas);
    }

    private void drawGrid(Canvas canvas, float cx, float cy) {
        // 十字线
        canvas.drawLine(cx, 0, cx, getHeight(), gridPaint);
        canvas.drawLine(0, cy, getWidth(), cy, gridPaint);

        // 同心圆
        float maxR = Math.min(getWidth(), getHeight()) * 0.4f;
        for (float r = maxR / 3; r <= maxR; r += maxR / 3) {
            canvas.drawCircle(cx, cy, r, gridPaint);
        }
    }

    private void drawHorizon(Canvas canvas, float cx, float cy) {
        // 简化的人工地平线 (根据Roll旋转)
        float lineLen = 300;
        float rad = rollDeg * 0.0174533f;
        float cosR = (float) Math.cos(rad);
        float sinR = (float) Math.sin(rad);

        float x1 = cx - lineLen * cosR;
        float y1 = cy - lineLen * sinR;
        float x2 = cx + lineLen * cosR;
        float y2 = cy + lineLen * sinR;

        canvas.save();

        // 上半部分蓝色 (天空)
        Path skyPath = new Path();
        skyPath.moveTo(0, 0);
        skyPath.lineTo(getWidth(), 0);
        skyPath.lineTo(getWidth(), y2);
        skyPath.lineTo(0, y1);
        skyPath.close();

        Paint skyPaint = new Paint();
        skyPaint.setColor(0x22000088);
        skyPaint.setStyle(Paint.Style.FILL);
        canvas.drawPath(skyPath, skyPaint);

        // 下半部分棕色 (地面)
        Paint groundPaint = new Paint();
        groundPaint.setColor(0x22448800);
        groundPaint.setStyle(Paint.Style.FILL);

        Path groundPath = new Path();
        groundPath.moveTo(0, y1);
        groundPath.lineTo(getWidth(), y2);
        groundPath.lineTo(getWidth(), getHeight());
        groundPath.lineTo(0, getHeight());
        groundPath.close();
        canvas.drawPath(groundPath, groundPaint);

        canvas.restore();

        // 地平线
        canvas.drawLine(x1, y1, x2, y2, horizonPaint);
    }

    private void drawTarget(Canvas canvas) {
        if (!calibrated) {
            // 未校准：显示提示
            infoPaint.setTextSize(16);
            infoPaint.setColor(0x88FFFFFF);
            String msg = "\u70B9\u51FB\u201C\u6821\u51C6\u6B63\u524D\u65B9\u201D\u5F00\u59CB";
            float tw = infoPaint.measureText(msg);
            canvas.drawText(msg, targetX - tw / 2, targetY + 10, infoPaint);
            return;
        }

        // 已校准：显示红色瞄准点 + 十字
        float r = 20;

        // 外圈
        targetPaint.setStyle(Paint.Style.STROKE);
        targetPaint.setStrokeWidth(3);
        targetPaint.setColor(0xFFFF4444);
        canvas.drawCircle(targetX, targetY, r, targetPaint);

        // 内圈
        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setColor(0x88FF4444);
        canvas.drawCircle(targetX, targetY, 6, targetPaint);

        // 十字线
        targetPaint.setStyle(Paint.Style.STROKE);
        canvas.drawLine(targetX - r * 1.5f, targetY, targetX + r * 1.5f, targetY, targetPaint);
        canvas.drawLine(targetX, targetY - r * 1.5f, targetX, targetY + r * 1.5f, targetPaint);
    }

    private void drawInfoText(Canvas canvas) {
        if (!showDebug) return;

        infoPaint.setTextSize(15);
        infoPaint.setColor(0xAAFFFFFF);

        String calibStatus = calibrated ? "已校准 ✓" : "未校准";
        String calibColor = calibrated ? "正前方" : "---";

        canvas.drawText("R "  + String.format("%+.1f°", rollDeg),   12, 24, infoPaint);
        canvas.drawText("P " + String.format("%+.1f°", pitchDeg), 12, 44, infoPaint);
        canvas.drawText("Y "   + String.format("%+.1f°", yawDeg),   12, 64, infoPaint);
        canvas.drawText("校准: " + calibStatus, 12, 88, infoPaint);
        canvas.drawText(String.format("B %.3f %.3f %.3f", biasX, biasY, biasZ), 12, 112, infoPaint);
        canvas.drawText(String.format("|G| %.3f", gyroBiasedLen), 12, 132, infoPaint);
    }

    public boolean isCalibrated() {
        return calibrated;
    }
}
