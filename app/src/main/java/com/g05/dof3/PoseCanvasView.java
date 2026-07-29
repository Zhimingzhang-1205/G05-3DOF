package com.g05.dof3;

import android.content.Context;
import android.graphics.*;
import android.view.View;

/**
 * 3D 姿态可视化 — 旋转立方体 + 世界固定虚拟桌面
 */
public class PoseCanvasView extends View {

    // ── 四元数 ──
    private float qw = 1.0f, qx = 0, qy = 0, qz = 0;
    private boolean calibrated = false;
    private float refQw = 1.0f, refQx = 0, refQy = 0, refQz = 0;
    private float rqw = 1.0f, rqx = 0, rqy = 0, rqz = 0;

    // 调试数据
    private float gyroBiasedLen;
    private float rawGx, rawGy, rawGz;
    private float rawAx, rawAy, rawAz;
    private boolean calibrationGuide = false;
    private boolean desktopOnly = false;
    public void setDesktopOnly(boolean v) { desktopOnly = v; postInvalidate(); }
    public boolean isDesktopOnly() { return desktopOnly; }

    // ── 虚拟桌面（世界空间固定，校准后定位） ──
    // 坐标：X=前向, Y=右, Z=上。透视 Z 为深度 + 前向偏移
    // 坐标：X=前向, Y=右, Z=上。透视以 Z 为深度，加前向距离为正
    // 桌面: X=右, Y=上, Z=前向(深度)
    private static final float TABLE_DEPTH = 4.0f;
    private static final float TABLE_W = 2.688f;
    private static final float TABLE_H = 1.512f;
    private static final float TABLE_DROP = 0.0f;
    private static final float[][] TABLE_CORNERS = {
        {-TABLE_W/2, -TABLE_DROP - TABLE_H/2, TABLE_DEPTH},
        { TABLE_W/2, -TABLE_DROP - TABLE_H/2, TABLE_DEPTH},
        { TABLE_W/2, -TABLE_DROP + TABLE_H/2, TABLE_DEPTH},
        {-TABLE_W/2, -TABLE_DROP + TABLE_H/2, TABLE_DEPTH},
    };

    // ── 立方体 ──
    private static final float[][] CUBE_VERT = {
        {-1,-1,-1},{ 1,-1,-1},{ 1,-1, 1},{-1,-1, 1},
        {-1, 1,-1},{ 1, 1,-1},{ 1, 1, 1},{-1, 1, 1}
    };
    private static final int[][] CUBE_EDGES = {
        {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
    };
    private static final int COLOR_X = 0xFFFF4444;
    private static final int COLOR_Y = 0xFF44FF44;
    private static final int COLOR_Z = 0xFF4488FF;
    private static final int[] EDGE_COLORS = {
        COLOR_Y,COLOR_X,COLOR_Y,COLOR_X,COLOR_Y,COLOR_X,COLOR_Y,COLOR_X,
        COLOR_Z,COLOR_Z,COLOR_Z,COLOR_Z
    };
    private float cubeScale = 0.008f;
    // 30° FOV: focal = (size/2) / tan(15°) * (600/size) = 300 / 0.2679 * 600/size
    // 简化为: FOCAL * size/600  → FOCAL = 300/0.2679 = 1120
    private static final float FOCAL = 1120.0f;

    private Paint linePaint, fillPaint, textPaint, axisLabelPaint;
    private Paint desktopFill, desktopBorder, desktopText;

    public interface DirectionLogger {
        void onDirectionData(float gx, float gy, float gz, float pitch, float yaw);
    }
    private DirectionLogger directionLogger;

    public PoseCanvasView(Context c) { super(c); init(); }
    public PoseCanvasView(Context c, android.util.AttributeSet a) { super(c, a); init(); }
    public PoseCanvasView(Context c, android.util.AttributeSet a, int d) { super(c, a, d); init(); }

    private void init() {
        linePaint = new Paint(); linePaint.setAntiAlias(true);
        linePaint.setStyle(Paint.Style.STROKE); linePaint.setStrokeWidth(3);

        fillPaint = new Paint(); fillPaint.setAntiAlias(true);
        fillPaint.setStyle(Paint.Style.FILL);

        textPaint = new Paint(); textPaint.setAntiAlias(true);
        textPaint.setColor(0xCCFFFFFF); textPaint.setTextSize(14);

        axisLabelPaint = new Paint(); axisLabelPaint.setAntiAlias(true);
        axisLabelPaint.setTextSize(28); axisLabelPaint.setFakeBoldText(true);

        desktopFill = new Paint(); desktopFill.setAntiAlias(true);
        desktopFill.setStyle(Paint.Style.FILL); desktopFill.setColor(Color.argb(180, 40, 40, 60));

        desktopBorder = new Paint(); desktopBorder.setAntiAlias(true);
        desktopBorder.setStyle(Paint.Style.STROKE); desktopBorder.setStrokeWidth(2);
        desktopBorder.setColor(Color.argb(200, 100, 180, 255));

        desktopText = new Paint(); desktopText.setAntiAlias(true);
        desktopText.setColor(Color.argb(220, 200, 220, 255));
        desktopText.setTextSize(18);
    }

    public void setDirectionLogger(DirectionLogger l) { this.directionLogger = l; }
    public void setCalibrationGuide(boolean e) { this.calibrationGuide = e; postInvalidate(); }
    public boolean isCalibrated() { return calibrated; }

    public void updateAttitude(float qw, float qx, float qy, float qz) {
        this.qw = qw; this.qx = qx; this.qy = qy; this.qz = qz;
        computeRelativeQuat();
        postInvalidate();
    }
    public void setGyroDebug(float bx, float by, float bz, float gLen) { this.gyroBiasedLen = gLen; }
    public void setRawGyro(float gx, float gy, float gz) { this.rawGx = gx; this.rawGy = gy; this.rawGz = gz; }
    public void setRawAccel(float ax, float ay, float az) { this.rawAx = ax; this.rawAy = ay; this.rawAz = az; }

    public void calibrateForward() {
        refQw = qw; refQx = qx; refQy = qy; refQz = qz;
        calibrated = true;
        calibrationGuide = false;
        computeRelativeQuat();
        postInvalidate();
    }
    public void resetCalibration() {
        calibrated = false;
        refQw = 1; refQx = 0; refQy = 0; refQz = 0;
        computeRelativeQuat();
        postInvalidate();
    }

    private void computeRelativeQuat() {
        if (calibrated) {
            rqw =  refQw * qw + refQx * qx + refQy * qy + refQz * qz;
            rqx =  refQw * qx - refQx * qw - refQy * qz + refQz * qy;
            rqy =  refQw * qy + refQx * qz - refQy * qw - refQz * qx;
            rqz =  refQw * qz - refQx * qy + refQy * qx - refQz * qw;
        } else {
            rqw = qw; rqx = qx; rqy = qy; rqz = qz;
        }
        float n = (float) Math.sqrt(rqw*rqw + rqx*rqx + rqy*rqy + rqz*rqz);
        if (n > 0.0001f) { rqw /= n; rqx /= n; rqy /= n; rqz /= n; }
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        float cx = getWidth() / 2.0f;
        float cy = getHeight() / 2.0f;
        float size = Math.min(getWidth(), getHeight());

        if (calibrationGuide) {
            drawCalibrationGuide(canvas, cx, cy);
        } else if (desktopOnly) {
            drawDesktop(canvas, cx, cy, size);
        } else {
            drawDesktop(canvas, cx, cy, size);
            drawCube(canvas, cx, cy, size);
            drawInfoText(canvas);
        }
    }

    // ── 世界固定虚拟桌面 ──
    // 坐标：X=前向, Y=右, Z=上
    // 透视：Z(上)为深度，加前向距离偏移使其为正
    // 屏幕：X(前向)为水平位置，Y(右)为垂直位置
    private void drawDesktop(Canvas canvas, float cx, float cy, float size) {
        float focal = FOCAL * (size / 600.0f);
        float[][] proj = new float[4][2];
        int visible = 0;
        for (int i = 0; i < 4; i++) {
            float[] p = rotateDesktop(TABLE_CORNERS[i][0], TABLE_CORNERS[i][1], TABLE_CORNERS[i][2]);
            float depth = p[2] + 0.5f;  // Z=前向=深度
            if (depth > 0.1f) visible++;
            proj[i][0] = cx + p[0] * focal / Math.max(depth, 0.1f);  // X(右)=水平
            proj[i][1] = cy - p[1] * focal / Math.max(depth, 0.1f);  // Y(上)=垂直
        }
        if (visible < 2) return;

        // 填充 + 边框
        Path path = new Path();
        path.moveTo(proj[0][0], proj[0][1]);
        for (int i = 1; i < 4; i++) path.lineTo(proj[i][0], proj[i][1]);
        path.close();
        canvas.drawPath(path, desktopFill);
        canvas.drawPath(path, desktopBorder);

        // 网格线
        desktopBorder.setStrokeWidth(1);
        desktopBorder.setColor(Color.argb(80, 150, 200, 255));
        for (int i = 1; i < 8; i++) {
            float t = (float)i / 8;
            for (int pass = 0; pass < 2; pass++) {
                float x1, y1, z1 = TABLE_DEPTH;
                float x2, y2, z2 = TABLE_DEPTH;
                if (pass == 0) {
                    x1 = -TABLE_W/2 + t*TABLE_W; y1 = -TABLE_DROP - TABLE_H/2;
                    x2 = x1; y2 = -TABLE_DROP + TABLE_H/2;
                } else {
                    x1 = -TABLE_W/2; y1 = -TABLE_DROP - TABLE_H/2 + t*TABLE_H;
                    x2 = TABLE_W/2; y2 = y1;
                }
                float[] p1 = rotateDesktop(x1, y1, z1);
                float[] p2 = rotateDesktop(x2, y2, z2);
                float d1 = p1[2] + 0.5f;
                float d2 = p2[2] + 0.5f;
                if (d1 > 0.05f && d2 > 0.05f) {
                    float sx1 = cx + p1[0] * focal / d1;
                    float sy1 = cy - p1[1] * focal / d1;
                    float sx2 = cx + p2[0] * focal / d2;
                    float sy2 = cy - p2[1] * focal / d2;
                    canvas.drawLine(sx1, sy1, sx2, sy2, desktopBorder);
                }
            }
        }
        desktopBorder.setStrokeWidth(2);
        desktopBorder.setColor(Color.argb(200, 100, 180, 255));

        // 文字
        float[] tp = rotateDesktop(-TABLE_W/2 + 0.08f, -TABLE_DROP + TABLE_H/2 - 0.10f, TABLE_DEPTH);
        float td = tp[2] + 0.5f;
        if (td > 0.1f) {
            float tx = cx + tp[0] * focal / td;
            float ty = cy - tp[1] * focal / td;
            desktopText.setColor(Color.argb(200, 200, 220, 255));
            desktopText.setTextSize(14);
            String[] lines = {"G05 桌面", "---", "R: 0°", "P: 0°", "Y: 0°"};
            for (int i = 0; i < lines.length; i++)
                canvas.drawText(lines[i], tx, ty + i * 18, desktopText);
        }
    }

    // ── 用相对四元数旋转世界点 ──
    private float[] rotatePoint(float wx, float wy, float wz) {
        return rotateQuat(wx, wy, wz, rqw, rqx, rqy, rqz);
    }

    // ── 桌面专用：摄像机与立方体反向旋转（左转→世界右移） ──
    private float[] rotateDesktop(float wx, float wy, float wz) {
        return rotateQuat(wx, wy, wz, rqw, -rqx, -rqy, -rqz);
    }

    private float[] rotateQuat(float wx, float wy, float wz,
                                float qw, float qx, float qy, float qz) {
        float px = qw * wx + qy * wz - qz * wy;
        float py = qw * wy - qx * wz + qz * wx;
        float pz = qw * wz + qx * wy - qy * wx;
        float pw = -qx * wx - qy * wy - qz * wz;
        float rx = pw * -qx + px * qw + py * -qz - pz * -qy;
        float ry = pw * -qy - px * -qz + py * qw + pz * -qx;
        float rz = pw * -qz + px * -qy - py * -qx + pz * qw;
        return new float[]{rx, ry, rz};
    }

    // ── 校准引导 ──
    private void drawCalibrationGuide(Canvas canvas, float cx, float cy) {
        textPaint.setColor(0xFFFFA500);
        textPaint.setTextSize(22);
        String msg = "面朝正前方，点击「正前方」";
        float tw = textPaint.measureText(msg);
        canvas.drawText(msg, cx - tw / 2, cy, textPaint);
        textPaint.setColor(0xCCFFFFFF);
        textPaint.setTextSize(16);
        String s2 = String.format("陀螺仪: %.3f %.3f %.3f", rawGx, rawGy, rawGz);
        float tw2 = textPaint.measureText(s2);
        canvas.drawText(s2, cx - tw2 / 2, cy + 30, textPaint);
    }

    // ── 立方体 ──
    private void drawCube(Canvas canvas, float cx, float cy, float size) {
        float s = size * 0.18f * cubeScale;
        float[][] proj = new float[8][2];
        float[] depths = new float[8];
        float focal = FOCAL * (size / 600.0f);

        for (int i = 0; i < 8; i++) {
            float vx = CUBE_VERT[i][0] * s;
            float vy = CUBE_VERT[i][1] * s;
            float vz = CUBE_VERT[i][2] * s;
            float[] r = rotatePoint(vx, vy, vz);
            float zView = r[2] + s * 3.0f;  // Z(上)=深度
            proj[i][0] = cx + r[0] * focal / Math.max(zView, 0.1f);  // X(前)=水平
            proj[i][1] = cy - r[1] * focal / Math.max(zView, 0.1f);  // Y(右)=垂直
            depths[i] = r[2];
        }

        int[] order = {0,1,2,3,4,5,6,7,8,9,10,11};
        float[] edgeD = new float[12];
        for (int i = 0; i < 12; i++) {
            int v0 = CUBE_EDGES[i][0], v1 = CUBE_EDGES[i][1];
            edgeD[i] = (depths[v0] + depths[v1]) / 2;
        }
        for (int i = 0; i < 12; i++)
            for (int j = i+1; j < 12; j++)
                if (edgeD[order[i]] > edgeD[order[j]]) { int t=order[i]; order[i]=order[j]; order[j]=t; }

        linePaint.setStrokeWidth(Math.max(2, size / 300.0f));
        for (int i = 0; i < 12; i++) {
            int ei = order[i], v0 = CUBE_EDGES[ei][0], v1 = CUBE_EDGES[ei][1];
            linePaint.setColor(EDGE_COLORS[ei]);
            float df = 0.5f + 0.5f * (edgeD[ei] / (s * 2) + 0.5f);
            df = Math.max(0.3f, Math.min(1.0f, df));
            linePaint.setAlpha((int)(0xCC * df));
            canvas.drawLine(proj[v0][0], proj[v0][1], proj[v1][0], proj[v1][1], linePaint);
        }
        drawAxisLabel(canvas, cx, cy, s, 1,0,0, "X", COLOR_X);
        drawAxisLabel(canvas, cx, cy, s, 0,1,0, "Y", COLOR_Y);
        drawAxisLabel(canvas, cx, cy, s, 0,0,1, "Z", COLOR_Z);
    }

    private void drawAxisLabel(Canvas canvas, float cx, float cy, float s,
                                float dx, float dy, float dz, String label, int color) {
        float[] r = rotatePoint(dx * s * 1.6f, dy * s * 1.6f, dz * s * 1.6f);
        float zView = r[2] + s * 3.0f;
        float focal = FOCAL * (Math.min(getWidth(), getHeight()) / 600.0f);
        float sx = cx + r[0] * focal / Math.max(zView, 0.1f);
        float sy = cy - r[1] * focal / Math.max(zView, 0.1f);
        axisLabelPaint.setColor(color);
        float tw = axisLabelPaint.measureText(label);
        canvas.drawText(label, sx - tw / 2, sy + 10, axisLabelPaint);
    }

    // ── 信息文字（右上角） ──
    private void drawInfoText(Canvas canvas) {
        float x = getWidth() - 200;
        float y = 20;
        textPaint.setTextSize(14);
        textPaint.setColor(0xFFFFFFFF);
        String calib = calibrated ? "✓" : "未校准";
        canvas.drawText("状态: " + calib, x, y, textPaint);
        if (calibrated) {
            float roll  = (float) Math.atan2(
                2.0f * (rqw * rqx + rqy * rqz),
                1.0f - 2.0f * (rqx * rqx + rqy * rqy)) * 57.29578f;
            float pitch = (float) Math.asin(
                Math.max(-1.0f, Math.min(1.0f, 2.0f * (rqw * rqy - rqz * rqx)))) * 57.29578f;
            float yaw   = (float) Math.atan2(
                2.0f * (rqw * rqz + rqx * rqy),
                1.0f - 2.0f * (rqy * rqy + rqz * rqz)) * 57.29578f;
            canvas.drawText(String.format("R:%+.0f° P:%+.0f° Y:%+.0f°", roll, pitch, yaw), x, y + 18, textPaint);
        }
        textPaint.setTextSize(11);
        textPaint.setColor(0xCCFFFFFF);
        canvas.drawText(String.format("G:%.3f", gyroBiasedLen), x, y + 36, textPaint);
    }
}
