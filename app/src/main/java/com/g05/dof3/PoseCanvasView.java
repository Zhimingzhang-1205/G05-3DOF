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
    private float biasedGx, biasedGy, biasedGz;
    private float rawAx, rawAy, rawAz;
    private boolean calibrationGuide = false;
    private boolean desktopOnly = false;
    public void setDesktopOnly(boolean v) { desktopOnly = v; postInvalidate(); }
    public boolean isDesktopOnly() { return desktopOnly; }

    // ── 虚拟桌面（世界空间固定，校准后定位） ──
    // 坐标：X=前向, Y=右, Z=上。透视 Z 为深度 + 前向偏移
    // 坐标：X=前向, Y=右, Z=上。透视以 Z 为深度，加前向距离为正
    // 桌面参数（保留 30° 铰链环绕，拉近面板使更大更清晰）
    private static final float TABLE_DEPTH = 3.0f;
    private static final float TABLE_W = 2.4f;
    private static final float TABLE_H = 1.6f;
    private static final float TABLE_DROP = 0.0f;
    private static final float TABLE_GAP = 0.05f; // 从中间面板边线的间距
    private static final float TABLE_ANGLE = 0.5236f; // 30° 铰链
    // 三个桌面（左/中/右）的 X 偏移（仅方向判断，铰链位置由 W/GAP 决定）
    private static final float[] TABLE_X_OFFSETS = {-TABLE_GAP, 0, TABLE_GAP};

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
    private final float[][] cubeProj = new float[8][2];
    private final float[] cubeDepths = new float[8];
    // 30° FOV: focal = (size/2) / tan(15°) * (600/size) = 300 / 0.2679 * 600/size
    // 简化为: FOCAL * size/600  → FOCAL = 300/0.2679 = 1120
    private static final float FOCAL = 1120.0f;

    private Paint linePaint, fillPaint, textPaint, axisLabelPaint;
    private Paint desktopFill, desktopBorder, desktopText;
    private Paint desktopShadow;

    // ── 桌面内容（左:导航/音频/通知, 中:时间/待办, 右:vibe coding窗口） ──
    private final java.text.SimpleDateFormat timeFormat =
            new java.text.SimpleDateFormat("HH:mm", java.util.Locale.US);
    private final java.text.SimpleDateFormat dateFormat =
            new java.text.SimpleDateFormat("EEE MMM dd", java.util.Locale.US);
    // 时钟缓存（每秒刷新一次，避免每帧格式化）
    private String cachedTime = "--:--";
    private String cachedDate = "";
    private long lastClockSec = 0;
    // 复用数组，避免每帧 new float[]（GC 抖动）
    private final float[] rotOut = new float[3];
    private final float[] projTmp = new float[3];
    private final float[][] panelProj = new float[4][2];
    private static final String[] TODO_ITEMS = {
            "Daily standup", "Reply emails", "Pick up package", "Write report"};
    // 音频/通知状态（占位，后续接真实数据）
    private boolean musicPlaying = true;
    private String musicTitle = "Sunny Day - Studio";
    private int notificationCount = 3;
    private String navInstruction = "Go straight 300m";
    // vibe coding 窗口内容（右侧面板）
    private String[] vibeLines = {
        "  vibe coding",
        "  ",
        "  \u2770 you: add yaw drift fix",
        "  \u2728 thinking...",
        "  \u2705 generated: Imu3Dof.java",
        "     - Monado-style 3DOF fusion",
        "     - adaptive gyro bias tracking",
        "  $ flutter build\u2026"
    };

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
        desktopFill.setStyle(Paint.Style.FILL); desktopFill.setColor(Color.TRANSPARENT);

        desktopBorder = new Paint(); desktopBorder.setAntiAlias(true);
        desktopBorder.setStyle(Paint.Style.STROKE); desktopBorder.setStrokeWidth(2);
        desktopBorder.setColor(Color.WHITE);

        desktopText = new Paint(); desktopText.setAntiAlias(true);
        desktopText.setColor(Color.WHITE);
        desktopText.setTextSize(18);

        desktopShadow = new Paint(); desktopShadow.setAntiAlias(true);
        desktopShadow.setStyle(Paint.Style.FILL);
        desktopShadow.setColor(0x66000000);
    }

    public void setDirectionLogger(DirectionLogger l) { this.directionLogger = l; }
    public void setCalibrationGuide(boolean e) { this.calibrationGuide = e; postInvalidate(); }
    public boolean isCalibrated() { return calibrated; }

    public void updateAttitude(float qw, float qx, float qy, float qz) {
        this.qw = qw; this.qx = qx; this.qy = qy; this.qz = qz;
        computeRelativeQuat();
        postInvalidate();
    }
    public void setGyroDebug(float bx, float by, float bz, float gLen) {
        this.biasedGx = bx; this.biasedGy = by; this.biasedGz = bz;
        this.gyroBiasedLen = gLen;
    }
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
    // ── 三个世界固定桌面（左/中/右） ──
    private void drawDesktop(Canvas canvas, float cx, float cy, float size) {
        float focal = FOCAL * (size / 600.0f);
        for (int p = 0; p < 3; p++)
            drawPanel(canvas, cx, cy, focal, TABLE_X_OFFSETS[p], p == 1);
    }
    private void drawPanel(Canvas canvas, float cx, float cy, float focal, float xOff, boolean isCenter) {
        float angle = isCenter ? 0 : (xOff < 0 ? -TABLE_ANGLE : TABLE_ANGLE);
        float ca = (float)Math.cos(angle), sa = (float)Math.sin(angle);
        float yb = -TABLE_DROP - TABLE_H/2, ye = -TABLE_DROP + TABLE_H/2;
        float hingeX = isCenter ? 0 : (xOff < 0 ? -(TABLE_W/2 + TABLE_GAP) : (TABLE_W/2 + TABLE_GAP));
        float[][] proj = panelProj;
        int visible = 0;
        for (int i = 0; i < 4; i++) {
            float lx, ly = (i == 0 || i == 3) ? yb : ye;
            float wx, wz;
            if (isCenter) {
                lx = (i < 2 ? -TABLE_W/2 : TABLE_W/2);
                wx = lx; wz = TABLE_DEPTH;
            } else {
                lx = (i < 2 ? 0 : TABLE_W) * (xOff < 0 ? -1 : 1);
                wx = hingeX + lx*ca;
                wz = TABLE_DEPTH - lx*sa;
            }
            float[] p = rotateDesktop(wx, ly, wz, rotOut);
            float d = p[2] + 0.5f;
            if (d > 0.1f) visible++;
            proj[i][0] = cx + p[0] * focal / Math.max(d, 0.1f);
            proj[i][1] = cy - p[1] * focal / Math.max(d, 0.1f);
        }
        if (visible < 3) return;
        // 桌面模式下先画投影（面板下方偏移阴影，增强悬浮感）
        if (desktopOnly) {
            Path shadowPath = new Path();
            float sh = focal * 0.06f; // 投影偏移量（随焦距缩放）
            shadowPath.moveTo(proj[0][0] + sh, proj[0][1] + sh);
            for (int i = 1; i < 4; i++) shadowPath.lineTo(proj[i][0] + sh, proj[i][1] + sh);
            shadowPath.close();
            canvas.drawPath(shadowPath, desktopShadow);
        }
        Path path = new Path();
        path.moveTo(proj[0][0], proj[0][1]);
        for (int i = 1; i < 4; i++) path.lineTo(proj[i][0], proj[i][1]);
        path.close();
        // 面板填充：桌面模式下半透明深色玻璃底（右侧终端纯黑），非桌面模式透明
        if (xOff > 0) {
            // 右侧终端：纯黑底
            desktopFill.setColor(0xFF000000);
        } else if (desktopOnly) {
            // 左/中面板：深色玻璃底，从黑背景中浮出
            desktopFill.setColor(0x26000000);
        } else {
            desktopFill.setColor(Color.TRANSPARENT);
        }
        canvas.drawPath(path, desktopFill);
        // 桌面模式（沉浸）下只留一条极细的半透明白边框，保持简洁但可见轮廓
        if (desktopOnly) {
            desktopBorder.setStrokeWidth(1);
            desktopBorder.setColor(0x22FFFFFF);
            canvas.drawPath(path, desktopBorder);
        } else {
            canvas.drawPath(path, desktopBorder);
        }
        // 网格（桌面模式隐藏）
        if (!desktopOnly) {
            desktopBorder.setStrokeWidth(1);
            desktopBorder.setColor(Color.WHITE);
        for (int i = 1; i < 6; i++) {
            float t = (float)i / 6;
            if (isCenter) {
                float cx0 = -TABLE_W/2 + t*TABLE_W;
                float[] pb = rotateDesktop(cx0, yb, TABLE_DEPTH, rotOut);
                float[] pt = rotateDesktop(cx0, ye, TABLE_DEPTH, projTmp);
                float db = pb[2]+0.5f, dt = pt[2]+0.5f;
                if (db>0.05f && dt>0.05f)
                    canvas.drawLine(cx+pb[0]*focal/db, cy-pb[1]*focal/db,
                                    cx+pt[0]*focal/dt, cy-pt[1]*focal/dt, desktopBorder);
                float cy0 = yb + t*TABLE_H;
                float[] pl = rotateDesktop(-TABLE_W/2, cy0, TABLE_DEPTH, rotOut);
                float[] pr = rotateDesktop(TABLE_W/2, cy0, TABLE_DEPTH, projTmp);
                float dl = pl[2]+0.5f, dr = pr[2]+0.5f;
                if (dl>0.05f && dr>0.05f)
                    canvas.drawLine(cx+pl[0]*focal/dl, cy-pl[1]*focal/dl,
                                    cx+pr[0]*focal/dr, cy-pr[1]*focal/dr, desktopBorder);
            } else {
                float sign = xOff < 0 ? -1f : 1f;
                float loc = t * TABLE_W * sign;
                float[] pb = rotateDesktop(hingeX + loc*ca, yb, TABLE_DEPTH - loc*sa, rotOut);
                float[] pt = rotateDesktop(hingeX + loc*ca, ye, TABLE_DEPTH - loc*sa, projTmp);
                float db = pb[2]+0.5f, dt = pt[2]+0.5f;
                if (db>0.05f && dt>0.05f)
                    canvas.drawLine(cx+pb[0]*focal/db, cy-pb[1]*focal/db,
                                    cx+pt[0]*focal/dt, cy-pt[1]*focal/dt, desktopBorder);
                float ly = yb + t*TABLE_H;
                float[] pl = rotateDesktop(hingeX, ly, TABLE_DEPTH, rotOut);
                float[] pr = rotateDesktop(hingeX + TABLE_W*sign*ca, ly, TABLE_DEPTH - TABLE_W*sign*sa, projTmp);
                float dl = pl[2]+0.5f, dr = pr[2]+0.5f;
                if (dl>0.05f && dr>0.05f)
                    canvas.drawLine(cx+pl[0]*focal/dl, cy-pl[1]*focal/dl,
                                    cx+pr[0]*focal/dr, cy-pr[1]*focal/dr, desktopBorder);
            }
        }
        }
        desktopBorder.setStrokeWidth(2);
        desktopBorder.setColor(Color.WHITE);
        // 绘制面板内容（左:导航/音频/通知, 中:时间/待办, 右:模拟终端）
        drawPanelContent(canvas, cx, cy, focal, xOff, isCenter);
    }

    // ── 面板局部坐标(lx,ly) → 屏幕坐标；返回 {sx, sy, depth}，不可见返回 null ──
    private float[] projectPanel(float cx, float cy, float focal, float xOff, boolean isCenter,
                                 float lx, float ly) {
        float angle = isCenter ? 0 : (xOff < 0 ? -TABLE_ANGLE : TABLE_ANGLE);
        float ca = (float)Math.cos(angle), sa = (float)Math.sin(angle);
        float hingeX = isCenter ? 0 : (xOff < 0 ? -(TABLE_W/2 + TABLE_GAP) : (TABLE_W/2 + TABLE_GAP));
        float wx, wz;
        if (isCenter) { wx = lx; wz = TABLE_DEPTH; }
        else { wx = hingeX + lx*ca; wz = TABLE_DEPTH - lx*sa; }
        float[] p = rotateDesktop(wx, ly, wz, rotOut);
        float d = p[2] + 0.5f;
        if (d < 0.1f) return null;
        projTmp[0] = cx + p[0]*focal/d;
        projTmp[1] = cy - p[1]*focal/d;
        projTmp[2] = d;
        return projTmp;
    }

    // ── 在面板局部坐标位置画一行文字（锚点居中） ──
    private void drawPanelText(Canvas canvas, float cx, float cy, float focal, float xOff, boolean isCenter,
                               float lx, float ly, String text, float size, int color) {
        float[] p = projectPanel(cx, cy, focal, xOff, isCenter, lx, ly);
        if (p == null || text == null) return;
        desktopText.setTextSize(size);
        desktopText.setColor(color);
        desktopText.setTextAlign(Paint.Align.CENTER);
        canvas.drawText(text, p[0], p[1], desktopText);
        desktopText.setTextAlign(Paint.Align.LEFT);
    }

    // ── 三个面板的内容 ──
    private void drawPanelContent(Canvas canvas, float cx, float cy, float focal, float xOff, boolean isCenter) {
        float w = TABLE_W, h = TABLE_H;
        if (isCenter) {
            // Middle: big digital clock + date + todo list (时钟每秒缓存)
            long nowSec = System.currentTimeMillis() / 1000;
            if (nowSec != lastClockSec) {
                lastClockSec = nowSec;
                cachedTime = timeFormat.format(new java.util.Date());
                cachedDate = dateFormat.format(new java.util.Date());
            }
            drawPanelText(canvas, cx, cy, focal, xOff, true, 0, h*0.30f, cachedTime, 72, 0xFFFFFFFF);
            drawPanelText(canvas, cx, cy, focal, xOff, true, 0, h*0.30f - 0.15f, cachedDate, 16, 0xFFAAAAAA);
            float ty = -h*0.02f;
            for (String item : TODO_ITEMS) {
                drawPanelText(canvas, cx, cy, focal, xOff, true, -w*0.30f, ty, "\u25A1 " + item, 17, 0xFFCCCCCC);
                ty += 0.12f;
            }
        } else if (xOff < 0) {
            // Left: navigation arrow, audio player, notifications
            float ty = h*0.30f;
            drawPanelText(canvas, cx, cy, focal, xOff, false, 0, ty, "\u25B2 " + navInstruction, 24, 0xFF44FF88);
            ty -= 0.22f;
            drawPanelText(canvas, cx, cy, focal, xOff, false, 0, ty,
                    (musicPlaying ? "\u266A " : "\u2205 ") + musicTitle, 16, 0xFF88CCFF);
            ty -= 0.22f;
            drawPanelText(canvas, cx, cy, focal, xOff, false, 0, ty,
                    "\uD83D\uDD14 " + notificationCount + " notifications", 16, 0xFFFFCC44);
        } else {
            // Right: vibe coding window (black bg, green mono text)
            float ty = h*0.36f;
            for (int i = 0; i < vibeLines.length; i++) {
                String line = vibeLines[i];
                int color = 0xFF33FF66;
                if (i == 0) color = 0xFF00FF88;          // title
                else if (line.startsWith("  \u2770")) color = 0xFF66CCFF;  // user
                else if (line.startsWith("  \u2728")) color = 0xFFFFCC44;  // thinking
                else if (line.startsWith("  \u2705")) color = 0xFF33FF66;  // generated
                else if (line.startsWith("  $")) color = 0xFFFFFFFF;       // prompt
                drawPanelText(canvas, cx, cy, focal, xOff, false, -w*0.34f, ty, line, 14, color);
                ty -= 0.12f;
            }
            // realtime attitude line
            drawPanelText(canvas, cx, cy, focal, xOff, false, -w*0.34f, ty,
                    String.format("  > yaw %.1f\u00B0 pitch %.1f\u00B0", getYawDeg(), getPitchDeg()),
                    14, 0xFF55AA88);
        }
    }

    // 供终端行显示姿态（简化：从相对四元数取欧拉角）
    private float getYawDeg() {
        float yaw = (float)Math.atan2(2*(rqw*rqz + rqx*rqy), 1 - 2*(rqy*rqy + rqz*rqz));
        return (float)Math.toDegrees(yaw);
    }
    private float getPitchDeg() {
        float pitch = (float)Math.asin(Math.max(-1, Math.min(1, 2*(rqw*rqy - rqz*rqx))));
        return (float)Math.toDegrees(pitch);
    }

    // ── 用相对四元数旋转世界点 ──
    private float[] rotatePoint(float wx, float wy, float wz) {
        return rotateQuat(wx, wy, wz, rqw, rqx, rqy, rqz, rotOut);
    }

    // ── 桌面专用：摄像机与立方体反向旋转（左转→世界右移） ──
    private float[] rotateDesktop(float wx, float wy, float wz, float[] out) {
        return rotateQuat(wx, wy, wz, rqw, -rqx, -rqy, -rqz, out);
    }

    private float[] rotateQuat(float wx, float wy, float wz,
                                float qw, float qx, float qy, float qz, float[] out) {
        float px = qw * wx + qy * wz - qz * wy;
        float py = qw * wy - qx * wz + qz * wx;
        float pz = qw * wz + qx * wy - qy * wx;
        float pw = -qx * wx - qy * wy - qz * wz;
        float rx = pw * -qx + px * qw + py * -qz - pz * -qy;
        float ry = pw * -qy - px * -qz + py * qw + pz * -qx;
        float rz = pw * -qz + px * -qy - py * -qx + pz * qw;
        out[0] = rx; out[1] = ry; out[2] = rz;
        return out;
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
        float[][] proj = cubeProj;
        float[] depths = cubeDepths;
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
            // 旋转矩阵法提取欧拉角（无 ±90° 奇异点）
            float r20 = 2.0f * (rqx * rqz - rqw * rqy);
            float r21 = 2.0f * (rqy * rqz + rqw * rqx);
            float r22 = 1.0f - 2.0f * (rqx * rqx + rqy * rqy);
            float r10 = 2.0f * (rqx * rqy + rqw * rqz);
            float r00 = 1.0f - 2.0f * (rqy * rqy + rqz * rqz);
            float roll  = (float) Math.atan2(r21, r22) * 57.29578f;
            float pitch = (float) Math.asin(Math.max(-1.0f, Math.min(1.0f, -r20))) * 57.29578f;
            float yaw   = (float) Math.atan2(r10, r00) * 57.29578f;
            canvas.drawText(String.format("R:%+.0f° P:%+.0f° Y:%+.0f°", roll, pitch, yaw), x, y + 18, textPaint);
        }
        textPaint.setTextSize(10);
        textPaint.setColor(0xCCFFFFFF);
        canvas.drawText(String.format("G%.2f B%.1f/%.1f/%.1f R%.1f/%.1f/%.1f",
            gyroBiasedLen, biasedGx, biasedGy, biasedGz, rawGx, rawGy, rawGz), x, y + 36, textPaint);
    }
}
