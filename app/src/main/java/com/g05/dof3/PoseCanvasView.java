package com.g05.dof3;

import android.content.Context;
import android.graphics.*;
import android.view.View;

/**
 * 3DOF 姿态可视化画布 — HUD 风格
 *
 * 显示:
 * - 顶部罗盘条：360° 水平方位，菱形标记指示参考方向
 * - 中心十字线：当前注视方向
 * - 参考方向点：固定在空间中的方向标记，转头时移向边缘
 * - 姿态数据：R/P/Y + 偏置信息
 */
public class PoseCanvasView extends View {

    private Paint gridPaint, axisPaint, targetPaint, infoPaint, compassPaint;

    // 当前姿态
    private float rollDeg = 0.0f;
    private float pitchDeg = 0.0f;
    private float yawDeg = 0.0f;

    // 陀螺仪调试数据
    private float biasX, biasY, biasZ;
    private float gyroBiasedLen;

    // 校准参考
    private boolean calibrated = false;
    private float refRoll = 0.0f;
    private float refPitch = 0.0f;
    private float refYaw = 0.0f;

    // 参考方向屏幕位置
    private float targetX, targetY;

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
        axisPaint.setColor(0x66FFFFFF);
        axisPaint.setStyle(Paint.Style.STROKE);
        axisPaint.setStrokeWidth(1);
        axisPaint.setAntiAlias(true);

        targetPaint = new Paint();
        targetPaint.setColor(0xFFFF4444);
        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setAntiAlias(true);

        infoPaint = new Paint();
        infoPaint.setColor(0xCCFFFFFF);
        infoPaint.setTextSize(16);
        infoPaint.setAntiAlias(true);

        compassPaint = new Paint();
        compassPaint.setColor(0x6644FF44);
        compassPaint.setStyle(Paint.Style.STROKE);
        compassPaint.setStrokeWidth(2);
        compassPaint.setAntiAlias(true);
        compassPaint.setTextSize(11);
    }

    public void updateAttitude(float rollDeg, float pitchDeg, float yawDeg) {
        this.rollDeg = rollDeg;
        this.pitchDeg = pitchDeg;
        this.yawDeg = yawDeg;

        calculateTargetPosition();
        postInvalidate();
    }

    public void setGyroDebug(float biasX, float biasY, float biasZ, float gyroBiasedLen) {
        this.biasX = biasX;
        this.biasY = biasY;
        this.biasZ = biasZ;
        this.gyroBiasedLen = gyroBiasedLen;
    }

    public void calibrateForward() {
        refRoll = rollDeg;
        refPitch = pitchDeg;
        refYaw = yawDeg;
        calibrated = true;
        calculateTargetPosition();
        postInvalidate();
    }

    public void resetCalibration() {
        calibrated = false;
        refRoll = 0; refPitch = 0; refYaw = 0;
        calculateTargetPosition();
        postInvalidate();
    }

    public boolean isCalibrated() {
        return calibrated;
    }

    private void calculateTargetPosition() {
        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;

        if (!calibrated) {
            targetX = cx;
            targetY = cy;
            return;
        }

        // 相对偏航角（水平方向差异）
        float deltaYaw = yawDeg - refYaw;
        float deltaPitch = pitchDeg - refPitch;

        // 灵敏度：1° ≈ 10px
        float sensitivity = 10.0f;

        // Yaw 左右，Pitch 上下
        targetX = cx - deltaYaw * sensitivity;
        targetY = cy + deltaPitch * sensitivity;

        // 限制在屏幕范围内（留边距）
        float maxR = Math.min(getWidth(), getHeight()) * 0.45f;
        float dx = targetX - cx;
        float dy = targetY - cy;
        float dist = (float) Math.sqrt(dx * dx + dy * dy);
        if (dist > maxR) {
            targetX = cx + dx / dist * maxR;
            targetY = cy + dy / dist * maxR;
        }
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);

        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;

        // 1. 中心十字线（当前注视方向）
        drawCrosshair(canvas, cx, cy);

        // 2. 顶部罗盘条（水平方位）
        drawCompass(canvas, cx);

        // 3. 参考方向标记
        drawReferenceMarker(canvas, cx, cy);

        // 4. 姿态数据 + 偏置
        drawInfoText(canvas);
    }

    /**
     * 中心十字线
     */
    private void drawCrosshair(Canvas canvas, float cx, float cy) {
        int len = 16;
        int gap = 4;

        axisPaint.setStrokeWidth(1);
        axisPaint.setColor(0x88FFFFFF);

        // 水平线
        canvas.drawLine(cx - len - gap, cy, cx - gap, cy, axisPaint);
        canvas.drawLine(cx + gap, cy, cx + len + gap, cy, axisPaint);

        // 垂直线
        canvas.drawLine(cx, cy - len - gap, cx, cy - gap, axisPaint);
        canvas.drawLine(cx, cy + gap, cx, cy + len + gap, axisPaint);

        // 中心小点
        axisPaint.setStyle(Paint.Style.FILL);
        axisPaint.setColor(0x88FFFFFF);
        canvas.drawCircle(cx, cy, 2, axisPaint);
        axisPaint.setStyle(Paint.Style.STROKE);
    }

    /**
     * 顶部罗盘条
     */
    private void drawCompass(Canvas canvas, float cx) {
        float topY = 20;
        float compassW = getWidth() - 40; // 左右各 20px 边距
        float leftX = (getWidth() - compassW) / 2f;

        // 罗盘背景弧线
        compassPaint.setStrokeWidth(1);
        compassPaint.setColor(0x33FFFFFF);
        canvas.drawLine(leftX, topY, leftX + compassW, topY, compassPaint);

        // 刻度：-90° ~ +90°
        float degPerPx = 180f / compassW;
        int markerInterval = 15; // 每15°一个刻度

        for (int deg = -90; deg <= 90; deg += markerInterval) {
            float px = leftX + (deg + 90) / 180f * compassW;
            boolean isMajor = (deg % 45 == 0);

            compassPaint.setStrokeWidth(isMajor ? 2 : 1);
            compassPaint.setColor(isMajor ? 0x88FFFFFF : 0x44FFFFFF);
            float tickLen = isMajor ? 8 : 4;
            canvas.drawLine(px, topY, px, topY + tickLen, compassPaint);

            // 大刻度标度数
            if (isMajor && deg != 0) {
                String label = deg + "°";
                float tw = compassPaint.measureText(label);
                canvas.drawText(label, px - tw / 2, topY + tickLen + 12, compassPaint);
            }
        }

        // 中心0°标记（当前注视方向）
        compassPaint.setStrokeWidth(2);
        compassPaint.setColor(0xAA44FF44);
        float centerPx = leftX + 90f / 180f * compassW;
        canvas.drawLine(centerPx, topY - 4, centerPx, topY + 10, compassPaint);

        // 参考方向标记（菱形）
        if (calibrated) {
            float deltaYaw = yawDeg - refYaw;
            // 将偏航角映射到罗盘位置
            float refPx = leftX + ((-deltaYaw) + 90) / 180f * compassW;
            // 限制在罗盘范围内
            refPx = Math.max(leftX + 4, Math.min(leftX + compassW - 4, refPx));

            // 绿色菱形
            Paint diamond = new Paint();
            diamond.setColor(0xFFFF4444);
            diamond.setStyle(Paint.Style.FILL);
            diamond.setAntiAlias(true);

            Path path = new Path();
            float ds = 5;
            path.moveTo(refPx, topY - 2);
            path.lineTo(refPx + ds, topY - 2 - ds);
            path.lineTo(refPx, topY - 2 - ds * 2);
            path.lineTo(refPx - ds, topY - 2 - ds);
            path.close();
            canvas.drawPath(path, diamond);
        }

        // 底部 R/P/Y 小字
        compassPaint.setColor(0x88FFFFFF);
        compassPaint.setTextSize(11);
        String yawLabel = String.format("Y:%.0f°", yawDeg);
        float tw = compassPaint.measureText(yawLabel);
        canvas.drawText(yawLabel, leftX, topY + 28, compassPaint);
        String pitchLabel = String.format("P:%.0f°", pitchDeg);
        canvas.drawText(pitchLabel, leftX + compassW / 2 - compassPaint.measureText(pitchLabel) / 2, topY + 28, compassPaint);
        String rollLabel = String.format("R:%.0f°", rollDeg);
        canvas.drawText(rollLabel, leftX + compassW - compassPaint.measureText(rollLabel), topY + 28, compassPaint);
    }

    /**
     * 参考方向标记
     */
    private void drawReferenceMarker(Canvas canvas, float cx, float cy) {
        if (!calibrated) {
            targetPaint.setColor(0x88FFFFFF);
            targetPaint.setTextSize(15);
            String msg = "点击校准设置正前方";
            float tw = targetPaint.measureText(msg);
            canvas.drawText(msg, cx - tw / 2, cy + 5, targetPaint);
            return;
        }

        // 红色参考方向圈 + 十字
        float r = 12;

        targetPaint.setStyle(Paint.Style.STROKE);
        targetPaint.setStrokeWidth(2);
        targetPaint.setColor(0xFFFF4444);
        canvas.drawCircle(targetX, targetY, r, targetPaint);

        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setColor(0x88FF4444);
        canvas.drawCircle(targetX, targetY, 4, targetPaint);

        targetPaint.setStyle(Paint.Style.STROKE);
        canvas.drawLine(targetX - r * 1.3f, targetY, targetX + r * 1.3f, targetY, targetPaint);
        canvas.drawLine(targetX, targetY - r * 1.3f, targetX, targetY + r * 1.3f, targetPaint);

        // 标签
        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setTextSize(12);
        targetPaint.setColor(0xAAFF4444);
        String label = "正前方";
        float tw = targetPaint.measureText(label);
        canvas.drawText(label, targetX - tw / 2, targetY - r - 6, targetPaint);
    }

    /**
     * 陀螺仪调试数据（左下角）
     */
    private void drawInfoText(Canvas canvas) {
        infoPaint.setColor(0xAAFFFFFF);
        infoPaint.setTextSize(14);

        float bx = 8;
        float by = getHeight() - 50;

        String calibStatus = calibrated ? "已校准 ✓" : "未校准";
        canvas.drawText("校准: " + calibStatus, bx, by, infoPaint);

        if (calibrated) {
            float deltaYaw = yawDeg - refYaw;
            float deltaPitch = pitchDeg - refPitch;
            canvas.drawText(String.format("偏航: %+.1f°  俯仰: %+.1f°", deltaYaw, deltaPitch), bx, by + 16, infoPaint);
        }

        // 调试数据（更小的字）
        infoPaint.setTextSize(11);
        infoPaint.setColor(0x66FFFFFF);
        canvas.drawText(String.format("B %.3f %.3f %.3f |G| %.3f", biasX, biasY, biasZ, gyroBiasedLen), bx, by + 32, infoPaint);
    }
}
