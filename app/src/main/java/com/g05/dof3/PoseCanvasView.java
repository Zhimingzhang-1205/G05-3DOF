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

    // ── 离屏面板渲染（内容贴在面板平面上，随面板透视）──
    private static final int PANEL_BMP_W = 768;   // 面板位图逻辑分辨率（2.4×1.6 世界单位 × 320px/单位）
    private static final int PANEL_BMP_H = 512;
    private static final int BMP_SCALE = 2;        // 离屏 2x 超采样，贴图缩放后大幅减少锯齿
    private final Bitmap[] panelBitmaps = new Bitmap[3];
    private final Canvas[] panelCanvases = new Canvas[3];
    private final Matrix panelMatrix = new Matrix();
    private final float[] bmpSrc = new float[8];
    private final float[] panelDst = new float[8];
    private Paint panelFill, panelBorder, panelTitle, panelCorner;
    private Paint panelTextGlow;   // 发光文字
    private Paint panelAccent, panelDim, panelLine;
    private Paint panelFilter;     // 贴图双线性滤波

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
    private String weatherText = "\u2600 26\u00B0C Clear";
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

        // ── 离屏面板渲染 Paint ──
        panelFill = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelFill.setStyle(Paint.Style.FILL);
        panelBorder = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelBorder.setStyle(Paint.Style.STROKE);
        panelTitle = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelTitle.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL));
        panelCorner = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelCorner.setStyle(Paint.Style.STROKE);
        panelCorner.setStrokeCap(Paint.Cap.ROUND);
        panelTextGlow = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelTextGlow.setTypeface(Typeface.create("sans-serif-light", Typeface.NORMAL));
        panelAccent = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelDim = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelLine = new Paint(Paint.ANTI_ALIAS_FLAG);
        panelLine.setStyle(Paint.Style.STROKE);
        panelLine.setStrokeWidth(1.5f);

        panelFilter = new Paint(Paint.FILTER_BITMAP_FLAG | Paint.ANTI_ALIAS_FLAG);
    }

    public void setDirectionLogger(DirectionLogger l) { this.directionLogger = l; }
    public void setCalibrationGuide(boolean e) { this.calibrationGuide = e; postInvalidate(); }
    public boolean isCalibrated() { return calibrated; }

    /** 创建/复用面板位图（2x 超采样） */
    private void ensurePanelBitmaps() {
        for (int i = 0; i < 3; i++) {
            if (panelBitmaps[i] == null || panelBitmaps[i].isRecycled()) {
                panelBitmaps[i] = Bitmap.createBitmap(
                        PANEL_BMP_W * BMP_SCALE, PANEL_BMP_H * BMP_SCALE, Bitmap.Config.ARGB_8888);
                panelCanvases[i] = new Canvas(panelBitmaps[i]);
                // 绘制时按 2x 缩放：逻辑坐标 768x512 → 实际 1536x1024
                panelCanvases[i].scale(BMP_SCALE, BMP_SCALE);
            }
        }
    }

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
        // 记录四角的局部坐标，用于动态贴图映射（侧屏顶点顺序与中间屏不同）
        float[] cornerLx = {0,0,0,0}, cornerLy = {0,0,0,0};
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
            cornerLx[i] = lx;
            cornerLy[i] = ly;
            float[] p = rotateDesktop(wx, ly, wz, rotOut);
            float d = p[2] + 0.5f;
            if (d > 0.1f) visible++;
            proj[i][0] = cx + p[0] * focal / Math.max(d, 0.1f);
            proj[i][1] = cy - p[1] * focal / Math.max(d, 0.1f);
        }
        if (visible < 3) return;
        Path path = new Path();
        path.moveTo(proj[0][0], proj[0][1]);
        for (int i = 1; i < 4; i++) path.lineTo(proj[i][0], proj[i][1]);
        path.close();
        // 右侧面板：纯黑底（模拟终端/vibe窗口）
        if (!isCenter && xOff > 0) {
            desktopFill.setColor(0xFF000000);
        } else {
            desktopFill.setColor(Color.TRANSPARENT);
        }
        canvas.drawPath(path, desktopFill);
        // 桌面模式（沉浸）下隐藏白色边框/网格线，保持简洁
        if (!desktopOnly) {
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
        // ── 面板内容：离屏渲染 → 按面板四角透视贴图 ──
        drawPanelContentToBitmap(xOff, isCenter);
        int bmpIdx = isCenter ? 1 : (xOff < 0 ? 0 : 2);
        Bitmap bmp = panelBitmaps[bmpIdx];
        if (bmp != null && !bmp.isRecycled() && visible >= 3) {
            // bitmap 四角 → 面板投影四角（动态映射：按局部坐标计算，侧屏不镜像）
            // 面板局部坐标范围: lx ∈ [-TABLE_W/2, TABLE_W/2] 或侧屏 [0, ±TABLE_W], ly ∈ [-TABLE_H/2, TABLE_H/2]
            // bitmap: u ∈ [0, W] 对应 lx 从小到大, v ∈ [0, H] 对应 ly 从大到小（顶部）
            float lxMin = cornerLx[0], lxMax = cornerLx[0];
            for (int i = 1; i < 4; i++) {
                if (cornerLx[i] < lxMin) lxMin = cornerLx[i];
                if (cornerLx[i] > lxMax) lxMax = cornerLx[i];
            }
            float lyMax = -TABLE_H/2; // yb = -0.8
            float lyMin = -TABLE_H/2;
            for (int i = 0; i < 4; i++) {
                if (cornerLy[i] < lyMin) lyMin = cornerLy[i];
                if (cornerLy[i] > lyMax) lyMax = cornerLy[i];
            }
            for (int i = 0; i < 4; i++) {
                float u = (cornerLx[i] - lxMin) / (lxMax - lxMin) * PANEL_BMP_W * BMP_SCALE;
                float v = (lyMax - cornerLy[i]) / (lyMax - lyMin) * PANEL_BMP_H * BMP_SCALE;
                bmpSrc[i*2]   = u;
                bmpSrc[i*2+1] = v;
                panelDst[i*2]   = proj[i][0];
                panelDst[i*2+1] = proj[i][1];
            }
            panelMatrix.setPolyToPoly(bmpSrc, 0, panelDst, 0, 4);
            canvas.drawBitmap(bmp, panelMatrix, panelFilter);
        }
    }

    // ── SVG Path 解析器（用于扁平图标）──
    private static Path parseSvgPath(String d) {
        Path p = new Path();
        float cx = 0, cy = 0, sx = 0, sy = 0; // 当前点/起点
        float lastCtrlX = 0, lastCtrlY = 0;
        char lastCmd = 0;
        java.util.regex.Matcher m = java.util.regex.Pattern.compile(
            "[MmZzLlHhVvCcQqAa]|[-+]?(?:\\d*\\.\\d+|\\d+\\.?)(?:[eE][-+]?\\d+)?").matcher(d);
        java.util.List<String> tokens = new java.util.ArrayList<>();
        while (m.find()) tokens.add(m.group());
        int idx = 0;
        while (idx < tokens.size()) {
            String tok = tokens.get(idx++);
            char cmd = tok.charAt(0);
            if (Character.isLetter(cmd)) {
                lastCmd = cmd;
                if (cmd == 'Z' || cmd == 'z') {
                    p.close(); cx = sx; cy = sy;
                    continue;
                }
            } else {
                cmd = lastCmd; // 重复使用上次命令
                idx--;
            }
            boolean rel = Character.isLowerCase(cmd);
            char up = Character.toUpperCase(cmd);
            switch (up) {
                case 'M': {
                    float x = next(tokens, idx++), y = next(tokens, idx++);
                    if (rel) { x += cx; y += cy; }
                    if (idx == 2 + (rel?0:0)) {} // 忽略判断
                    p.moveTo(x, y); sx = x; sy = y; cx = x; cy = y;
                    lastCmd = rel ? 'l' : 'L'; // 后续多个点按直线
                    break;
                }
                case 'L': {
                    float x = next(tokens, idx++), y = next(tokens, idx++);
                    if (rel) { x += cx; y += cy; }
                    p.lineTo(x, y); cx = x; cy = y;
                    break;
                }
                case 'H': {
                    float x = next(tokens, idx++);
                    if (rel) x += cx;
                    p.lineTo(x, cy); cx = x;
                    break;
                }
                case 'V': {
                    float y = next(tokens, idx++);
                    if (rel) y += cy;
                    p.lineTo(cx, y); cy = y;
                    break;
                }
                case 'C': {
                    float x1 = next(tokens, idx++), y1 = next(tokens, idx++);
                    float x2 = next(tokens, idx++), y2 = next(tokens, idx++);
                    float x = next(tokens, idx++), y = next(tokens, idx++);
                    if (rel) { x1 += cx; y1 += cy; x2 += cx; y2 += cy; x += cx; y += cy; }
                    p.cubicTo(x1, y1, x2, y2, x, y);
                    lastCtrlX = x2; lastCtrlY = y2; cx = x; cy = y;
                    break;
                }
                case 'Q': {
                    float x1 = next(tokens, idx++), y1 = next(tokens, idx++);
                    float x = next(tokens, idx++), y = next(tokens, idx++);
                    if (rel) { x1 += cx; y1 += cy; x += cx; y += cy; }
                    p.quadTo(x1, y1, x, y);
                    lastCtrlX = x1; lastCtrlY = y1; cx = x; cy = y;
                    break;
                }
                case 'A': {
                    float rx = next(tokens, idx++), ry = next(tokens, idx++);
                    float rot = next(tokens, idx++);
                    boolean large = next(tokens, idx++) != 0;
                    boolean sweep = next(tokens, idx++) != 0;
                    float x = next(tokens, idx++), y = next(tokens, idx++);
                    if (rel) { x += cx; y += cy; }
                    arcTo(p, cx, cy, x, y, rx, ry, rot, large, sweep);
                    cx = x; cy = y;
                    break;
                }
            }
        }
        return p;
    }

    private static float next(java.util.List<String> t, int i) {
        return Float.parseFloat(t.get(i));
    }

    /** SVG 椭圆弧 → Path.arcTo */
    private static void arcTo(Path p, float x1, float y1, float x2, float y2,
                              float rx, float ry, float rotDeg, boolean large, boolean sweep) {
        rx = Math.abs(rx); ry = Math.abs(ry);
        if (rx == 0 || ry == 0) { p.lineTo(x2, y2); return; }
        if (x1 == x2 && y1 == y2) return;
        float dx2 = (x1-x2)/2, dy2 = (y1-y2)/2;
        double rad = Math.toRadians(rotDeg);
        double cosr = Math.cos(rad), sinr = Math.sin(rad);
        double x1p = cosr*dx2 + sinr*dy2;
        double y1p = -sinr*dx2 + cosr*dy2;
        double rxs = rx*rx, rys = ry*ry;
        double x1ps = x1p*x1p, y1ps = y1p*y1p;
        double lam = x1ps/rxs + y1ps/rys;
        if (lam > 1) { double s = Math.sqrt(lam); rx *= s; ry *= s; rxs = rx*rx; rys = ry*ry; }
        double num = rxs*rys - rxs*y1ps - rys*x1ps;
        double den = rxs*y1ps + rys*x1ps;
        double coef = (num/den < 0) ? 0 : Math.sqrt(Math.max(0, num/den));
        if (large == sweep) coef = -coef;
        double cxp = coef * (rx*y1p/ry);
        double cyp = coef * (-ry*x1p/rx);
        double cx = cosr*cxp - sinr*cyp + (x1+x2)/2.0;
        double cy = sinr*cxp + cosr*cyp + (y1+y2)/2.0;
        double ux = (x1p-cxp)/rx, uy = (y1p-cyp)/ry;
        double vx = (-x1p-cxp)/rx, vy = (-y1p-cyp)/ry;
        double a1 = Math.toDegrees(Math.atan2(uy, ux));
        double da = Math.toDegrees(Math.atan2(uy*vx-ux*vy, ux*vx+uy*vy));
        if (sweep && da < 0) da += 360;
        if (!sweep && da > 0) da -= 360;
        android.graphics.RectF oval = new android.graphics.RectF((float)(cx-rx), (float)(cy-ry), (float)(cx+rx), (float)(cy+ry));
        p.arcTo(oval, (float)a1, (float)da);
    }

    // ── 扁平图标库（Feather 风格，24x24 视口，与预览页一致）──
    private static final java.util.Map<String, String> ICONS = new java.util.HashMap<>();
    static {
        ICONS.put("sun", "M12 17a5 5 0 1 0 0-10 5 5 0 0 0 0 10zM12 1v2M12 21v2M4.22 4.22l1.42 1.42M18.36 18.36l1.42 1.42M1 12h2M21 12h2M4.22 19.78l1.42-1.42M18.36 5.64l1.42-1.42");
        ICONS.put("bell", "M18 8A6 6 0 0 0 6 8c0 7-3 9-3 9h18s-3-2-3-9zM13.73 21a2 2 0 0 1-3.46 0");
        ICONS.put("battery", "M1 8h16v8H1zM17 10h4v4h-4");
        ICONS.put("music", "M9 18V5l12-2v13M6 18a3 3 0 1 0 6 0 3 3 0 0 0-6 0zM18 16a3 3 0 1 0 6 0 3 3 0 0 0-6 0z");
        ICONS.put("nav", "M3 11l19-9-9 19-2-8-8-2z");
        ICONS.put("phone", "M22 16.92v3a2 2 0 0 1-2.18 2 19.79 19.79 0 0 1-8.63-3.07 19.5 19.5 0 0 1-6-6 19.79 19.79 0 0 1-3.07-8.67A2 2 0 0 1 4.11 2h3a2 2 0 0 1 2 1.72 12.84 12.84 0 0 0 .7 2.81 2 2 0 0 1-.45 2.11L8.09 9.91a16 16 0 0 0 6 6l1.27-1.27a2 2 0 0 1 2.11-.45 12.84 12.84 0 0 0 2.81.7A2 2 0 0 1 22 16.92z");
        ICONS.put("msg", "M21 11.5a8.38 8.38 0 0 1-.9 3.8 8.5 8.5 0 0 1-7.6 4.7 8.38 8.38 0 0 1-3.8-.9L3 21l1.9-5.7a8.38 8.38 0 0 1-.9-3.8 8.5 8.5 0 0 1 4.7-7.6 8.38 8.38 0 0 1 3.8-.9h.5a8.48 8.48 0 0 1 8 8v.5z");
        ICONS.put("cpu", "M4 4h16v16H4zM9 9h6v6H9zM9 1v3M15 1v3M9 20v3M15 20v3M1 9h3M1 15h3M20 9h3M20 15h3");
        ICONS.put("terminal", "M4 17l6-6-6-6M12 19h8");
        ICONS.put("calendar", "M3 4h18v18H3zM16 2v4M8 2v4M3 10h18");
        ICONS.put("mail", "M2 4h20v16H2zM22 6l-10 7L2 6");
        ICONS.put("file", "M13 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V9zM13 2v7h7");
        ICONS.put("check", "M20 6L9 17l-5-5");
        ICONS.put("play", "M5 3l14 9-14 9z");
        ICONS.put("skipback", "M19 20L9 12l10-8zM5 19V5");
        ICONS.put("skipfwd", "M5 4l10 8-10 8zM19 20V4");
        ICONS.put("pin", "M21 10c0 7-9 13-9 13s-9-6-9-13a9 9 0 0 1 18 0zM12 13a3 3 0 1 0 0-6 3 3 0 0 0 0 6z");
        ICONS.put("zap", "M13 2L3 14h9l-1 8 10-12h-9l1-8z");
        ICONS.put("compass", "M12 22a10 10 0 1 0 0-20 10 10 0 0 0 0 20zM16.24 7.76l-2.12 6.36-6.36 2.12 2.12-6.36z");
        ICONS.put("wifi", "M5 12.55a11 11 0 0 1 14.08 0M1.42 9a16 16 0 0 1 21.16 0M8.53 16.11a6 6 0 0 1 6.95 0M12 20h.01");
        ICONS.put("heart", "M20.84 4.61a5.5 5.5 0 0 0-7.78 0L12 5.67l-1.06-1.06a5.5 5.5 0 0 0-7.78 7.78l1.06 1.06L12 21.23l7.78-7.78 1.06-1.06a5.5 5.5 0 0 0 0-7.78z");
        ICONS.put("cloud", "M18 10h-1.26A8 8 0 1 0 9 20h9a5 5 0 0 0 0-10z");
        ICONS.put("github", "M12 2a10 10 0 0 0-3.16 19.49c.5.09.68-.22.68-.48v-1.7c-2.78.6-3.37-1.34-3.37-1.34-.45-1.16-1.11-1.47-1.11-1.47-.91-.62.07-.6.07-.6 1 .07 1.53 1.03 1.53 1.03.89 1.52 2.34 1.08 2.91.83.09-.65.35-1.09.63-1.34-2.22-.25-4.55-1.11-4.55-4.94 0-1.09.39-1.98 1.03-2.68-.1-.25-.45-1.27.1-2.64 0 0 .84-.27 2.75 1.02a9.58 9.58 0 0 1 5 0c1.91-1.29 2.75-1.02 2.75-1.02.55 1.37.2 2.39.1 2.64.64.7 1.03 1.59 1.03 2.68 0 3.84-2.34 4.68-4.57 4.93.36.31.68.92.68 1.85V21c0 .27.18.58.69.48A10 10 0 0 0 12 2z");
    }

    /** 绘制扁平描边图标（逻辑坐标） */
    private void drawIcon(Canvas pc, String name, float cx, float cy, float size, int color, float weight) {
        String d = ICONS.get(name);
        if (d == null) return;
        Path p = parseSvgPath(d);
        panelBorder.setColor(color);
        panelBorder.setStyle(Paint.Style.STROKE);
        panelBorder.setStrokeWidth(weight * 24f / size); // 保持视觉粗细
        panelBorder.setStrokeCap(Paint.Cap.ROUND);
        panelBorder.setStrokeJoin(Paint.Join.ROUND);
        pc.save();
        pc.translate(cx - size/2f, cy - size/2f);
        pc.scale(size/24f, size/24f);
        pc.drawPath(p, panelBorder);
        pc.restore();
    }

    // ── 三个面板的内容（扁平风格，离屏渲染） ──

    private void drawPanelContentToBitmap(float xOff, boolean isCenter) {
        ensurePanelBitmaps();
        int bmpIdx = isCenter ? 1 : (xOff < 0 ? 0 : 2);
        Canvas pc = panelCanvases[bmpIdx];
        pc.drawColor(Color.TRANSPARENT, PorterDuff.Mode.CLEAR);

        if (isCenter) {
            // ── 中间屏：状态总览（无边框无背景，内容浮在空间中）──
            long nowSec = System.currentTimeMillis() / 1000;
            if (nowSec != lastClockSec) {
                lastClockSec = nowSec;
                cachedTime = timeFormat.format(new java.util.Date());
                cachedDate = dateFormat.format(new java.util.Date());
            }
            // 大时钟（主视觉）
            setText(panelTextGlow, 110f, Paint.Align.CENTER, 0xFFFFFFFF, "sans-serif-light");
            pc.drawText(cachedTime, PANEL_BMP_W/2f, 160, panelTextGlow);
            // 日期（次级）
            setText(panelDim, 18f, Paint.Align.CENTER, 0x8CFFFFFF, "sans-serif-light");
            pc.drawText(cachedDate.toUpperCase(), PANEL_BMP_W/2f, 192, panelDim);
            // 天气（太阳图标 + 温度）
            drawIcon(pc, "sun", PANEL_BMP_W/2f-70, 252, 26, 0xFFFFD54F, 2f);
            setText(panelTextGlow, 24f, Paint.Align.LEFT, 0xFFFFFFFF, "sans-serif-light");
            pc.drawText("26\u00B0C", PANEL_BMP_W/2f-48, 259, panelTextGlow);
            setText(panelDim, 16f, Paint.Align.LEFT, 0x80FFFFFF, "sans-serif-light");
            pc.drawText("Clear \u00B7 Sunny", PANEL_BMP_W/2f+24, 259, panelDim);
            // 分隔细线
            panelLine.setColor(0x26FFFFFF);
            panelLine.setStrokeWidth(1f);
            pc.drawLine(PANEL_BMP_W/2f-120, 288, PANEL_BMP_W/2f+120, 288, panelLine);
            // 待办标题
            setText(panelTitle, 13f, Paint.Align.LEFT, 0x59FFFFFF, "sans-serif-medium");
            pc.drawText("TODAY", 170, 314, panelTitle);
            // 待办列表（勾选/空心圆 + 文字）
            float ty = 346;
            for (int i = 0; i < TODO_ITEMS.length; i++) {
                if (i < 1) {
                    drawIcon(pc, "check", 186, ty-7, 18, 0xFF4FC3F7, 2.5f);
                    setText(panelTextGlow, 19f, Paint.Align.LEFT, 0x59FFFFFF, "sans-serif-light");
                } else {
                    panelBorder.setColor(0x66FFFFFF);
                    panelBorder.setStyle(Paint.Style.STROKE);
                    panelBorder.setStrokeWidth(1.5f);
                    pc.drawCircle(186, ty-7, 9, panelBorder);
                    setText(panelTextGlow, 19f, Paint.Align.LEFT, 0xD9FFFFFF, "sans-serif-light");
                }
                pc.drawText(TODO_ITEMS[i], 208, ty, panelTextGlow);
                ty += 32;
            }
            // 底部状态行（WiFi / 铃铛 / 电池）
            drawIcon(pc, "wifi", 150, 482, 20, 0xE64FC3F7, 2f);
            setText(panelDim, 15f, Paint.Align.LEFT, 0x99FFFFFF, "sans-serif-light");
            pc.drawText("Connected", 178, 487, panelDim);
            drawIcon(pc, "bell", 330, 482, 20, 0xE6FFCC44, 2f);
            pc.drawText("3", 358, 487, panelDim);
            drawIcon(pc, "battery", 470, 482, 22, 0x99FFFFFF, 2f);
            pc.drawText("82%", 500, 487, panelDim);
        } else if (xOff < 0) {
            // ── 左屏：导航/媒体/通讯（无边框）──
            // 导航（纸飞机图标，绿色主视觉）
            drawIcon(pc, "nav", PANEL_BMP_W/2f, 100, 44, 0xFF00E676, 2f);
            setText(panelTextGlow, 30f, Paint.Align.CENTER, 0xFFFFFFFF, "sans-serif-light");
            pc.drawText("Go straight", PANEL_BMP_W/2f, 170, panelTextGlow);
            setText(panelDim, 20f, Paint.Align.CENTER, 0x99FFFFFF, "sans-serif-light");
            pc.drawText("300m \u00B7 take exit 2", PANEL_BMP_W/2f, 200, panelDim);
            // ETA 徽章（圆角）
            panelFill.setColor(0x2600E676);
            pc.drawRoundRect(PANEL_BMP_W/2f-80, 220, PANEL_BMP_W/2f+80, 250, 15, 15, panelFill);
            setText(panelTextGlow, 16f, Paint.Align.CENTER, 0xFF00E676, "sans-serif-medium");
            pc.drawText("ETA 5 min", PANEL_BMP_W/2f, 241, panelTextGlow);
            // 分隔
            panelLine.setColor(0x1FFFFFFF);
            panelLine.setStrokeWidth(1f);
            pc.drawLine(120, 280, PANEL_BMP_W-120, 280, panelLine);
            // 音乐（音符图标 + 曲名 + 进度条 + 控制）
            drawIcon(pc, "music", 120, 330, 22, 0xFF88CCFF, 2f);
            setText(panelTextGlow, 20f, Paint.Align.LEFT, 0xFFFFFFFF, "sans-serif-light");
            pc.drawText("Sunny Day", 156, 336, panelTextGlow);
            setText(panelDim, 14f, Paint.Align.LEFT, 0x80FFFFFF, "sans-serif-light");
            pc.drawText("The Studio \u00B7 2:41 / 4:20", 156, 358, panelDim);
            // 进度条
            panelLine.setColor(0x26FFFFFF);
            panelLine.setStrokeWidth(3f);
            panelLine.setStrokeCap(Paint.Cap.ROUND);
            pc.drawLine(120, 382, PANEL_BMP_W-120, 382, panelLine);
            panelLine.setColor(0xFF88CCFF);
            pc.drawLine(120, 382, 120 + (PANEL_BMP_W-240)*0.62f, 382, panelLine);
            // 播放控制
            drawIcon(pc, "skipback", PANEL_BMP_W/2f-70, 415, 20, 0xB3FFFFFF, 2f);
            drawIcon(pc, "play", PANEL_BMP_W/2f, 415, 24, 0xFF88CCFF, 2f);
            drawIcon(pc, "skipfwd", PANEL_BMP_W/2f+70, 415, 20, 0xB3FFFFFF, 2f);
            // 分隔
            panelLine.setColor(0x1FFFFFFF);
            panelLine.setStrokeWidth(1f);
            pc.drawLine(120, 445, PANEL_BMP_W-120, 445, panelLine);
            // 通讯（消息 + 电话）
            drawIcon(pc, "msg", 120, 478, 20, 0xFFFFCC44, 2f);
            setText(panelTextGlow, 17f, Paint.Align.LEFT, 0xCCFFFFFF, "sans-serif-light");
            pc.drawText("3 unread messages", 152, 483, panelTextGlow);
            drawIcon(pc, "phone", PANEL_BMP_W/2f+10, 478, 20, 0x8CFFFFFF, 2f);
            setText(panelDim, 17f, Paint.Align.LEFT, 0x8CFFFFFF, "sans-serif-light");
            pc.drawText("1 missed call", PANEL_BMP_W/2f+42, 483, panelDim);
        } else {
            // ── 右屏：AI 工作台（无边框）──
            // 标题（芯片图标 + 文字）
            drawIcon(pc, "cpu", 110, 48, 24, 0xFFB388FF, 2f);
            setText(panelTitle, 18f, Paint.Align.LEFT, 0xFFB388FF, "sans-serif-medium");
            panelTitle.setLetterSpacing(2f);
            pc.drawText("AI WORKSPACE", 146, 54, panelTitle);
            panelTitle.setLetterSpacing(0f);
            // 对话区：用户（右侧，闪电图标）/ AI（左侧，芯片/勾选）
            drawIcon(pc, "zap", PANEL_BMP_W-100, 118, 20, 0xFF80D8FF, 2f);
            setText(panelTextGlow, 16f, Paint.Align.RIGHT, 0xD9FFFFFF, "sans-serif-light");
            pc.drawText("fix the yaw drift", PANEL_BMP_W-140, 123, panelTextGlow);
            drawIcon(pc, "cpu", 110, 152, 18, 0xFF00E5A0, 2f);
            setText(panelTextGlow, 15f, Paint.Align.LEFT, 0xFF00E5A0, "sans-serif-light");
            pc.drawText("Optimized Imu3Dof.java", 140, 157, panelTextGlow);
            setText(panelDim, 15f, Paint.Align.LEFT, 0x99FFFFFF, "sans-serif-light");
            pc.drawText("  \u00B7 Monado fusion tuned", 140, 180, panelDim);
            pc.drawText("  \u00B7 bias tracking adapted", 140, 201, panelDim);
            drawIcon(pc, "zap", PANEL_BMP_W-100, 240, 20, 0xFF80D8FF, 2f);
            setText(panelTextGlow, 16f, Paint.Align.RIGHT, 0xD9FFFFFF, "sans-serif-light");
            pc.drawText("build & deploy", PANEL_BMP_W-140, 245, panelTextGlow);
            drawIcon(pc, "check", 110, 270, 18, 0xFF69F0AE, 2.5f);
            setText(panelTextGlow, 15f, Paint.Align.LEFT, 0xFF69F0AE, "sans-serif-light");
            pc.drawText("Build successful \u00B7 APK 34MB", 140, 275, panelTextGlow);
            // 分隔
            panelLine.setColor(0x1FFFFFFF);
            panelLine.setStrokeWidth(1f);
            pc.drawLine(90, 310, PANEL_BMP_W-90, 310, panelLine);
            // 终端行 + 闪烁光标
            setText(panelTextGlow, 16f, Paint.Align.LEFT, 0xFFFFFFFF, "monospace");
            pc.drawText("$ flutter run", 100, 345, panelTextGlow);
            if ((System.currentTimeMillis() / 500) % 2 == 0) {
                setText(panelDim, 16f, Paint.Align.LEFT, 0x66FFFFFF, "monospace");
                pc.drawText("\u258D", 100 + panelTextGlow.measureText("$ flutter run") + 6, 345, panelDim);
            }
            // 快捷应用（4 个扁平图标）
            setText(panelDim, 12f, Paint.Align.CENTER, 0x59FFFFFF, "sans-serif-medium");
            String[][] apps = {{"file","DOCS"},{"calendar","CAL"},{"mail","MAIL"},{"github","GIT"}};
            float ax = 110;
            for (String[] app : apps) {
                drawIcon(pc, app[0], ax, 400, 26, 0xBFFFFFFF, 1.8f);
                pc.drawText(app[1], ax, 428, panelDim);
                ax += 160;
            }
            // 底部状态
            drawIcon(pc, "heart", 110, 470, 18, 0x66FFFFFF, 2f);
            setText(panelDim, 14f, Paint.Align.LEFT, 0x66FFFFFF, "sans-serif-light");
            pc.drawText("All systems nominal", 138, 474, panelDim);
        }
    }

    /** 便捷：设置文字 Paint 参数 */
    private void setText(Paint p, float size, Paint.Align align, int color, String typeface) {
        p.setTextSize(size);
        p.setTextAlign(align);
        p.setColor(color);
        p.setTypeface(Typeface.create(typeface, Typeface.NORMAL));
        p.setShadowLayer(0, 0, 0, 0);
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
