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

    private Paint axisPaint, targetPaint, infoPaint, compassPaint, arrowPaint;

    // 当前四元数
    private float qw = 1.0f, qx = 0, qy = 0, qz = 0;

    // 参考四元数（校准时的姿态）
    private boolean calibrated = false;
    private float refQw = 1.0f, refQx = 0, refQy = 0, refQz = 0;

    // 陀螺仪调试数据
    private float biasX, biasY, biasZ;
    private float gyroBiasedLen;

    // 原始陀螺仪数据（方向检测用）
    private float rawGx, rawGy, rawGz;
    // 原始加速度数据（方向检测用）
    private float rawAx, rawAy, rawAz;

    // 相对姿态（用于显示）
    private float relRoll, relPitch, relYaw;

    // 参考方向屏幕位置
    private float targetX, targetY;

    // 校准引导模式
    private boolean calibrationGuide = false;

    // 日志上报接口
    private DirectionLogger directionLogger;

    public interface DirectionLogger {
        void onDirectionData(float gx, float gy, float gz, float pitch, float yaw);
    }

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

        arrowPaint = new Paint();
        arrowPaint.setColor(0x44FFFFFF);
        arrowPaint.setStyle(Paint.Style.STROKE);
        arrowPaint.setStrokeWidth(2);
        arrowPaint.setAntiAlias(true);
        arrowPaint.setTextSize(20);
        arrowPaint.setFakeBoldText(true);
    }

    public void setDirectionLogger(DirectionLogger logger) {
        this.directionLogger = logger;
    }

    public void setCalibrationGuide(boolean enabled) {
        this.calibrationGuide = enabled;
        postInvalidate();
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

    public void setRawGyro(float gx, float gy, float gz) {
        this.rawGx = gx;
        this.rawGy = gy;
        this.rawGz = gz;
    }

    public void setRawAccel(float ax, float ay, float az) {
        this.rawAx = ax;
        this.rawAy = ay;
        this.rawAz = az;
    }

    /**
     * 校准当前姿态为参考
     */
    public void calibrateForward() {
        refQw = qw; refQx = qx; refQy = qy; refQz = qz;
        calibrated = true;
        calibrationGuide = false;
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

    private void computeRelativePose() {
        float rqw, rqx, rqy, rqz;

        if (calibrated) {
            rqw =  refQw * qw + refQx * qx + refQy * qy + refQz * qz;
            rqx =  refQw * qx - refQx * qw - refQy * qz + refQz * qy;
            rqy =  refQw * qy + refQx * qz - refQy * qw - refQz * qx;
            rqz =  refQw * qz - refQx * qy + refQy * qx - refQz * qw;
        } else {
            rqw = qw; rqx = qx; rqy = qy; rqz = qz;
        }

        float norm = (float) Math.sqrt(rqw*rqw + rqx*rqx + rqy*rqy + rqz*rqz);
        if (norm > 0.0001f) {
            rqw /= norm; rqx /= norm; rqy /= norm; rqz /= norm;
        }

        // 轴交换后前向是 codeX = (1,0,0)，用四元数旋转得到参考方向在当前坐标系中的指向
        // 旋转矩阵第一列：rotateVector((1,0,0), q_rel)
        float vx = 1.0f - 2.0f * (rqy * rqy + rqz * rqz); // 前方分量
        float vy = 2.0f * (rqx * rqy + rqw * rqz);         // 水平分量
        float vz = 2.0f * (rqx * rqz - rqw * rqy);         // 垂直分量

        // 计算屏幕偏移角度（无万向节死锁）
        relYaw   = (float) Math.atan2(vy, vx) * 57.29578f;
        relPitch = (float) Math.atan2(vz, vx) * 57.29578f;

        // Roll 仅供显示
        relRoll  = (float) Math.atan2(
            2.0f * (rqw * rqx + rqy * rqz),
            1.0f - 2.0f * (rqx * rqx + rqy * rqy)) * 57.29578f;

        // 校准引导模式：上报方向数据
        if (calibrationGuide && directionLogger != null) {
            directionLogger.onDirectionData(rawGx, rawGy, rawGz, relPitch, relYaw);
        }
    }

    private void calculateTargetPosition() {
        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;

        if (!calibrated || calibrationGuide) {
            targetX = cx;
            targetY = cy;
            return;
        }

        float sensitivity = 10.0f;
        targetX = cx - relYaw * sensitivity;
        targetY = cy + relPitch * sensitivity;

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

        if (calibrationGuide) {
            drawCalibrationGuide(canvas, cx, cy);
        } else {
            drawCrosshair(canvas, cx, cy);
            drawCompass(canvas, cx);
            drawReferenceMarker(canvas, cx, cy);
        }
        drawInfoText(canvas);
    }

    /**
     * 校准引导界面：大号方向箭头 + 实时陀螺仪数据
     */
    private void drawCalibrationGuide(Canvas canvas, float cx, float cy) {
        // 四个方向箭头
        int arrowLen = 60;
        int arrowMargin = 80;

        arrowPaint.setColor(0xDDFFFFFF);
        arrowPaint.setStrokeWidth(3);
        arrowPaint.setTextSize(16);
        arrowPaint.setFakeBoldText(false);

        // 上箭头 (↑)
        arrowPaint.setColor(relPitch < -15 ? 0xFFFF4444 : 0xAAFFFFFF);
        canvas.drawLine(cx, cy - arrowMargin - arrowLen, cx, cy - arrowMargin, arrowPaint);
        canvas.drawLine(cx, cy - arrowMargin - arrowLen, cx - 15, cy - arrowMargin - arrowLen + 20, arrowPaint);
        canvas.drawLine(cx, cy - arrowMargin - arrowLen, cx + 15, cy - arrowMargin - arrowLen + 20, arrowPaint);
        float tw = arrowPaint.measureText("上");
        canvas.drawText("上 (点头)", cx - tw / 2, cy - arrowMargin - arrowLen - 10, arrowPaint);
        canvas.drawText(String.format("P:%.1f", relPitch), cx - tw / 2, cy - arrowMargin - 15, arrowPaint);

        // 下箭头 (↓)
        arrowPaint.setColor(relPitch > 15 ? 0xFFFF4444 : 0xAAFFFFFF);
        canvas.drawLine(cx, cy + arrowMargin, cx, cy + arrowMargin + arrowLen, arrowPaint);
        canvas.drawLine(cx, cy + arrowMargin + arrowLen, cx - 15, cy + arrowMargin + arrowLen - 20, arrowPaint);
        canvas.drawLine(cx, cy + arrowMargin + arrowLen, cx + 15, cy + arrowMargin + arrowLen - 20, arrowPaint);
        canvas.drawText("下 (低头)", cx - tw / 2, cy + arrowMargin + arrowLen + 20, arrowPaint);

        // 左箭头 (←)
        arrowPaint.setColor(relYaw < -15 ? 0xFFFF4444 : 0xAAFFFFFF);
        canvas.drawLine(cx - arrowMargin - arrowLen, cy, cx - arrowMargin, cy, arrowPaint);
        canvas.drawLine(cx - arrowMargin - arrowLen, cy, cx - arrowMargin - arrowLen + 20, cy - 15, arrowPaint);
        canvas.drawLine(cx - arrowMargin - arrowLen, cy, cx - arrowMargin - arrowLen + 20, cy + 15, arrowPaint);
        float tw2 = arrowPaint.measureText("左");
        canvas.drawText("左 (向左看)", cx - arrowMargin - arrowLen - tw2 - 10, cy + 5, arrowPaint);
        canvas.drawText(String.format("Y:%.1f", relYaw), cx - arrowMargin - 80, cy + 20, arrowPaint);

        // 右箭头 (→)
        arrowPaint.setColor(relYaw > 15 ? 0xFFFF4444 : 0xAAFFFFFF);
        canvas.drawLine(cx + arrowMargin, cy, cx + arrowMargin + arrowLen, cy, arrowPaint);
        canvas.drawLine(cx + arrowMargin + arrowLen, cy, cx + arrowMargin + arrowLen - 20, cy - 15, arrowPaint);
        canvas.drawLine(cx + arrowMargin + arrowLen, cy, cx + arrowMargin + arrowLen - 20, cy + 15, arrowPaint);
        canvas.drawText("右 (向右看)", cx + arrowMargin + arrowLen + 5, cy + 5, arrowPaint);

        // 原始陀螺仪 + 加速度数据显示
        arrowPaint.setColor(0xDDFFFFFF);
        arrowPaint.setTextSize(13);
        arrowPaint.setFakeBoldText(false);
        canvas.drawText(String.format("陀螺仪 X:%.2f Y:%.2f Z:%.2f", rawGx, rawGy, rawGz), 10, cy + 100, arrowPaint);
        canvas.drawText(String.format("加速度 X:%.2f Y:%.2f Z:%.2f", rawAx, rawAy, rawAz), 10, cy + 120, arrowPaint);

        // 底部提示（避开底部控制栏区域：640x480 下约 y>430 被遮挡）
        arrowPaint.setColor(0xFF44FF44);
        arrowPaint.setFakeBoldText(true);
        String msg = "→ 朝上下左右转头观察方向 ←";
        arrowPaint.setTextSize(18);
        float tw3 = arrowPaint.measureText(msg);
        canvas.drawText(msg, cx - tw3 / 2, getHeight() - 80, arrowPaint);
        msg = "静止后点击「校准」";
        arrowPaint.setTextSize(14);
        tw3 = arrowPaint.measureText(msg);
        canvas.drawText(msg, cx - tw3 / 2, getHeight() - 58, arrowPaint);
    }

    private void drawCrosshair(Canvas canvas, float cx, float cy) {
        int len = 16;
        int gap = 4;
        axisPaint.setStrokeWidth(1);
        axisPaint.setColor(0xCCFFFFFF);
        canvas.drawLine(cx - len - gap, cy, cx - gap, cy, axisPaint);
        canvas.drawLine(cx + gap, cy, cx + len + gap, cy, axisPaint);
        canvas.drawLine(cx, cy - len - gap, cx, cy - gap, axisPaint);
        canvas.drawLine(cx, cy + gap, cx, cy + len + gap, axisPaint);
        axisPaint.setStyle(Paint.Style.FILL);
        axisPaint.setColor(0xCCFFFFFF);
        canvas.drawCircle(cx, cy, 2, axisPaint);
        axisPaint.setStyle(Paint.Style.STROKE);
    }

    private void drawCompass(Canvas canvas, float cx) {
        float topY = 20;
        float compassW = getWidth() - 40;
        float leftX = (getWidth() - compassW) / 2f;

        compassPaint.setStrokeWidth(1);
        compassPaint.setColor(0xDDFFFFFF);
        canvas.drawLine(leftX, topY, leftX + compassW, topY, compassPaint);

        int markerInterval = 15;
        for (int deg = -90; deg <= 90; deg += markerInterval) {
            float px = leftX + (deg + 90) / 180f * compassW;
            boolean isMajor = (deg % 45 == 0);
            compassPaint.setStrokeWidth(isMajor ? 2 : 1);
            compassPaint.setColor(isMajor ? 0xDDFFFFFF : 0x99FFFFFF);
            float tickLen = isMajor ? 8 : 4;
            canvas.drawLine(px, topY, px, topY + tickLen, compassPaint);
            if (isMajor && deg != 0) {
                String label = deg + "°";
                float tw = compassPaint.measureText(label);
                canvas.drawText(label, px - tw / 2, topY + tickLen + 12, compassPaint);
            }
        }

        compassPaint.setStrokeWidth(2);
        compassPaint.setColor(0xFF44FF44);
        float centerPx = leftX + 90f / 180f * compassW;
        canvas.drawLine(centerPx, topY - 4, centerPx, topY + 10, compassPaint);

        if (calibrated) {
            float refPx = leftX + (relYaw + 90) / 180f * compassW;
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

        compassPaint.setColor(0xDDFFFFFF);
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
            targetPaint.setColor(0xDDFFFFFF);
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
        targetPaint.setColor(0xDDFF4444);
        canvas.drawCircle(targetX, targetY, 4, targetPaint);

        targetPaint.setStyle(Paint.Style.STROKE);
        canvas.drawLine(targetX - r * 1.3f, targetY, targetX + r * 1.3f, targetY, targetPaint);
        canvas.drawLine(targetX, targetY - r * 1.3f, targetX, targetY + r * 1.3f, targetPaint);

        targetPaint.setStyle(Paint.Style.FILL);
        targetPaint.setTextSize(12);
        targetPaint.setColor(0xFFFF4444);
        String label = "正前方";
        float tw2 = targetPaint.measureText(label);
        canvas.drawText(label, targetX - tw2 / 2, targetY - r - 6, targetPaint);
    }

    private void drawInfoText(Canvas canvas) {
        infoPaint.setColor(0xFFFFFFFF);
        infoPaint.setTextSize(14);
        float bx = 8;
        float by = getHeight() - 50;
        String calibStatus = calibrated ? "已校准 ✓" : "未校准";
        canvas.drawText("校准: " + calibStatus, bx, by, infoPaint);
        if (calibrated) {
            canvas.drawText(String.format("偏航: %+.1f°  俯仰: %+.1f°", relYaw, relPitch), bx, by + 16, infoPaint);
        }
        infoPaint.setTextSize(11);
        infoPaint.setColor(0xDDFFFFFF);
        canvas.drawText(String.format("B %.3f %.3f %.3f |G| %.3f", biasX, biasY, biasZ, gyroBiasedLen), bx, by + 32, infoPaint);
    }
}
