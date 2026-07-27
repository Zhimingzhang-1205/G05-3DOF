package com.g05.dof3;

import android.content.Context;
import android.graphics.*;
import android.view.View;

/**
 * 3DOF 姿态可视化画布 — HUD 风格
 *
 * 使用四元数计算相对姿态，避免欧拉角万向节死锁
 */
public class PoseCanvasView extends View {

    private Paint axisPaint, targetPaint, infoPaint, compassPaint;

    // 当前四元数
    private float qw = 1.0f, qx = 0, qy = 0, qz = 0;

    // 参考四元数（校准时的姿态）
    private boolean calibrated = false;
    private float refQw = 1.0f, refQx = 0, refQy = 0, refQz = 0;

    // 陀螺仪调试数据
    private float biasX, biasY, biasZ;
    private float gyroBiasedLen;

    // 相对姿态（用于显示）
    private float relRoll, relPitch, relYaw;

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

    /**
     * 更新四元数姿态
     */
    public void updateAttitude(float qw, float qx, float qy, float qz) {
        this.qw = qw; this.qx = qx; this.qy = qy; this.qz = qz;
        computeRelativePose();
        calculateTargetPosition();
        postInvalidate();
    }

    public void setGyroDebug(float biasX, float biasY, float biasZ, float gyroBiasedLen) {
        this.biasX = biasX;
        this.biasY = biasY;
        this.biasZ = biasZ;
        this.gyroBiasedLen = gyroBiasedLen;
    }

    /**
     * 校准当前姿态为参考
     */
    public void calibrateForward() {
        refQw = qw; refQx = qx; refQy = qy; refQz = qz;
        calibrated = true;
        computeRelativePose();
        calculateTargetPosition();
        postInvalidate();
    }

    public void resetCalibration() {
        calibrated = false;
        refQw = 1; refQx = 0; refQy = 0; refQz = 0;
        computeRelativePose();
        calculateTargetPosition();
        postInvalidate();
    }

    public boolean isCalibrated() { return calibrated; }

    /**
     * 计算相对姿态：q_rel = conjugate(q_ref) * q_current
     * 从相对四元数提取相对于参考的欧拉角
     */
    private void computeRelativePose() {
        float rqw, rqx, rqy, rqz;

        if (calibrated) {
            // conjugate(q_ref) = (refQw, -refQx, -refQy, -refQz)
            // q_rel = conj(q_ref) * q
            rqw =  refQw * qw + refQx * qx + refQy * qy + refQz * qz;
            rqx =  refQw * qx - refQx * qw - refQy * qz + refQz * qy;
            rqy =  refQw * qy + refQx * qz - refQy * qw - refQz * qx;
            rqz =  refQw * qz - refQx * qy + refQy * qx - refQz * qw;
        } else {
            rqw = qw; rqx = qx; rqy = qy; rqz = qz;
        }

        // 归一化
        float norm = (float) Math.sqrt(rqw*rqw + rqx*rqx + rqy*rqy + rqz*rqz);
        if (norm > 0.0001f) {
            rqw /= norm; rqx /= norm; rqy /= norm; rqz /= norm;
        }

        // 从相对四元数提取欧拉角（相对于参考的偏移）
        relRoll  = (float) Math.atan2(
            2.0f * (rqw * rqx + rqy * rqz),
            1.0f - 2.0f * (rqx * rqx + rqy * rqy));
        relPitch = (float) Math.asin(
            Math.max(-1.0f, Math.min(1.0f, 2.0f * (rqw * rqy - rqz * rqx))));
        relYaw   = (float) Math.atan2(
            2.0f * (rqw * rqz + rqx * rqy),
            1.0f - 2.0f * (rqy * rqy + rqz * rqz));

        // 转为度数
        relRoll  *= 57.29578f;
        relPitch *= 57.29578f;
        relYaw   *= 57.29578f;
    }

    private void calculateTargetPosition() {
        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;

        if (!calibrated) {
            targetX = cx;
            targetY = cy;
            return;
        }

        float sensitivity = 10.0f;

        // relYaw: 左右转头 → 水平偏移
        // relPitch: 上下点头 → 垂直偏移
        targetX = cx - relYaw * sensitivity;
        targetY = cy + relPitch * sensitivity;

        // 限制范围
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

        drawCrosshair(canvas, cx, cy);
        drawCompass(canvas, cx);
        drawReferenceMarker(canvas, cx, cy);
        drawInfoText(canvas);
    }

    private void drawCrosshair(Canvas canvas, float cx, float cy) {
        int len = 16;
        int gap = 4;
        axisPaint.setStrokeWidth(1);
        axisPaint.setColor(0x88FFFFFF);
        canvas.drawLine(cx - len - gap, cy, cx - gap, cy, axisPaint);
        canvas.drawLine(cx + gap, cy, cx + len + gap, cy, axisPaint);
        canvas.drawLine(cx, cy - len - gap, cx, cy - gap, axisPaint);
        canvas.drawLine(cx, cy + gap, cx, cy + len + gap, axisPaint);
        axisPaint.setStyle(Paint.Style.FILL);
        axisPaint.setColor(0x88FFFFFF);
        canvas.drawCircle(cx, cy, 2, axisPaint);
        axisPaint.setStyle(Paint.Style.STROKE);
    }

    private void drawCompass(Canvas canvas, float cx) {
        float topY = 20;
        float compassW = getWidth() - 40;
        float leftX = (getWidth() - compassW) / 2f;

        compassPaint.setStrokeWidth(1);
        compassPaint.setColor(0x33FFFFFF);
        canvas.drawLine(leftX, topY, leftX + compassW, topY, compassPaint);

        int markerInterval = 15;
        for (int deg = -90; deg <= 90; deg += markerInterval) {
            float px = leftX + (deg + 90) / 180f * compassW;
            boolean isMajor = (deg % 45 == 0);
            compassPaint.setStrokeWidth(isMajor ? 2 : 1);
            compassPaint.setColor(isMajor ? 0x88FFFFFF : 0x44FFFFFF);
            float tickLen = isMajor ? 8 : 4;
            canvas.drawLine(px, topY, px, topY + tickLen, compassPaint);
            if (isMajor && deg != 0) {
                String label = deg + "°";
                float tw = compassPaint.measureText(label);
                canvas.drawText(label, px - tw / 2, topY + tickLen + 12, compassPaint);
            }
        }

        compassPaint.setStrokeWidth(2);
        compassPaint.setColor(0xAA44FF44);
        float centerPx = leftX + 90f / 180f * compassW;
        canvas.drawLine(centerPx, topY - 4, centerPx, topY + 10, compassPaint);

        if (calibrated) {
            float refPx = leftX + (-relYaw + 90) / 180f * compassW;
            refPx = Math.max(leftX + 4, Math.min(leftX + compassW - 4, refPx));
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

        compassPaint.setColor(0x88FFFFFF);
        compassPaint.setTextSize(11);
        String yawLabel = String.format("Y:%.0f°", relYaw);
        float tw = compassPaint.measureText(yawLabel);
        canvas.drawText(yawLabel, leftX, topY + 28, compassPaint);
        String pitchLabel = String.format("P:%.0f°", relPitch);
        canvas.drawText(pitchLabel, leftX + compassW / 2 - compassPaint.measureText(pitchLabel) / 2, topY + 28, compassPaint);
        String rollLabel = String.format("R:%.0f°", relRoll);
        canvas.drawText(rollLabel, leftX + compassW - compassPaint.measureText(rollLabel), topY + 28, compassPaint);
    }

    private void drawReferenceMarker(Canvas canvas, float cx, float cy) {
        if (!calibrated) {
            targetPaint.setColor(0x88FFFFFF);
            targetPaint.setTextSize(15);
            String msg = "点击校准设置正前方";
            float tw = targetPaint.measureText(msg);
            canvas.drawText(msg, cx - tw / 2, cy + 5, targetPaint);
            return;
        }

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

        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setTextSize(12);
        targetPaint.setColor(0xAAFF4444);
        String label = "正前方";
        float tw2 = targetPaint.measureText(label);
        canvas.drawText(label, targetX - tw2 / 2, targetY - r - 6, targetPaint);
    }

    private void drawInfoText(Canvas canvas) {
        infoPaint.setColor(0xAAFFFFFF);
        infoPaint.setTextSize(14);
        float bx = 8;
        float by = getHeight() - 50;
        String calibStatus = calibrated ? "已校准 ✓" : "未校准";
        canvas.drawText("校准: " + calibStatus, bx, by, infoPaint);
        if (calibrated) {
            canvas.drawText(String.format("偏航: %+.1f°  俯仰: %+.1f°", relYaw, relPitch), bx, by + 16, infoPaint);
        }
        infoPaint.setTextSize(11);
        infoPaint.setColor(0x66FFFFFF);
        canvas.drawText(String.format("B %.3f %.3f %.3f |G| %.3f", biasX, biasY, biasZ, gyroBiasedLen), bx, by + 32, infoPaint);
    }
}
