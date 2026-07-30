package com.g05.dof3;

import android.content.Context;
import android.content.SharedPreferences;
import android.util.Log;

/**
 * ICM42688P 六面加速度计校准
 *
 * 包含两部分：
 *   1. Bias/Scale — 各轴零偏和尺度因子（原始值 → 精确物理值）
 *   2. AxisRotation — 传感器安装角度（传感器坐标系 → 眼镜体坐标系旋转四元数）
 *
 * 校准方法：
 *   在每个体轴朝上和朝下时静止采集数据，
 *   通过 3 个正交方向的加速度精确推导传感器安装矩阵。
 *
 * 体坐标系定义：
 *   眼镜 X = 前向（透过镜片看的方向）
 *   眼镜 Y = 右向（右耳方向）
 *   眼镜 Z = 上向（镜框顶方向）
 *
 * 6个面：
 *   Face 0: X+ up = 镜面朝上放平
 *   Face 1: X- up = 镜面朝下扣着
 *   Face 2: Y+ up = 左侧朝下（左躺）
 *   Face 3: Y- up = 右侧朝下（右躺）
 *   Face 4: Z+ up = 正常佩戴朝上（正放）
 *   Face 5: Z- up = 上下颠倒（倒置）
 */
public class IMUCalibration {

    private static final String TAG = "IMUCalibration";
    private static final String PREFS_NAME = "imu_calibration";
    private static final float IDEAL_RAW_PER_G = 8192.0f;

    // ── 6 个面 ──
    public static final int FACE_X_POS = 0;
    public static final int FACE_X_NEG = 1;
    public static final int FACE_Y_POS = 2;
    public static final int FACE_Y_NEG = 3;
    public static final int FACE_Z_POS = 4;
    public static final int FACE_Z_NEG = 5;
    public static final int TOTAL_FACES = 6;

    public static final String[] FACE_PROMPTS = {
        "朝上：镜面朝上放平 (X↑)",
        "前扣：镜面朝下扣着 (X↓)",
        "左躺：左侧朝下 (Y↑)",
        "右躺：右侧朝下 (Y↓)",
        "正放：正常佩戴朝上 (Z↑)",
        "倒置：上下颠倒  (Z↓)"
    };

    // ── 过程状态 ──
    private int[] rawSumsX, rawSumsY, rawSumsZ;
    private int[] sampleCounts;
    private int currentFace = 0;
    private boolean collecting = false;
    private boolean calibrationComplete = false;
    private static final int SAMPLES_PER_FACE = 30;

    // ── 结果：Bias/Scale ──
    private float biasX, biasY, biasZ;
    private float scaleX, scaleY, scaleZ;
    private boolean hasBiasScale = false;

    // ── 结果：轴旋转矩阵（传感器→体坐标系 3×3） ──
    private float rotQw = 1.0f, rotQx = 0, rotQy = 0, rotQz = 0;
    private boolean hasRotation = false;
    // 直接用矩阵存储（避免四元数转置混淆）
    private float[][] rotMatrix = new float[][]{{1,0,0},{0,1,0},{0,0,1}};

    // ── 结果：Gyro 比例修正（旋转90°实测） ──
    private float gyroCorrection = 1.0f;
    private long gyroCalibStartNs;           // 校准开始时间戳
    private float gyroCalibIntX, gyroCalibIntY, gyroCalibIntZ;  // 累计陀螺仪积分

    // ── 结果：体轴在传感器坐标系中的方向（用于调试） ──
    private float bodyXSx, bodyXSy, bodyXSz;
    private float bodyYSx, bodyYSy, bodyYSz;
    private float bodyZSx, bodyZSy, bodyZSz;

    // ── 校准过程控制 ──

    public void startCalibration() {
        rawSumsX = new int[TOTAL_FACES];
        rawSumsY = new int[TOTAL_FACES];
        rawSumsZ = new int[TOTAL_FACES];
        sampleCounts = new int[TOTAL_FACES];
        currentFace = 0;
        collecting = true;
        calibrationComplete = false;
        hasBiasScale = false;
        hasRotation = false;
    }

    public void addSample(int rawX, int rawY, int rawZ) {
        if (!collecting || currentFace >= TOTAL_FACES) return;
        rawSumsX[currentFace] += rawX;
        rawSumsY[currentFace] += rawY;
        rawSumsZ[currentFace] += rawZ;
        sampleCounts[currentFace]++;
    }

    public int getCurrentSamples() {
        return currentFace < TOTAL_FACES ? sampleCounts[currentFace] : 0;
    }

    public boolean isCurrentFaceComplete() {
        return sampleCounts[currentFace] >= SAMPLES_PER_FACE;
    }

    public int getCurrentFace() { return currentFace; }
    public int getTotalFaces() { return TOTAL_FACES; }

    public String getCurrentFacePrompt() {
        return currentFace < TOTAL_FACES ? FACE_PROMPTS[currentFace] : "校准完成 ✓";
    }

    public boolean isCollecting() { return collecting; }

    public boolean nextFace() {
        if (!isCurrentFaceComplete()) return true;
        if (currentFace >= TOTAL_FACES - 1) {
            collecting = false;
            computeCalibration();
            calibrationComplete = true;
            return false;
        }
        currentFace++;
        return true;
    }

    // ── 校准计算 ──

    private void computeCalibration() {
        if (hasBiasScale) return;

        // 各面的均值 (x, y, z 分量)
        float[] mXp = faceAvg(rawSumsX, rawSumsY, rawSumsZ, sampleCounts, FACE_X_POS);
        float[] mXn = faceAvg(rawSumsX, rawSumsY, rawSumsZ, sampleCounts, FACE_X_NEG);
        float[] mYp = faceAvg(rawSumsX, rawSumsY, rawSumsZ, sampleCounts, FACE_Y_POS);
        float[] mYn = faceAvg(rawSumsX, rawSumsY, rawSumsZ, sampleCounts, FACE_Y_NEG);
        float[] mZp = faceAvg(rawSumsX, rawSumsY, rawSumsZ, sampleCounts, FACE_Z_POS);
        float[] mZn = faceAvg(rawSumsX, rawSumsY, rawSumsZ, sampleCounts, FACE_Z_NEG);

        if (!valid(mXp) || !valid(mXn) || !valid(mYp) || !valid(mYn) || !valid(mZp) || !valid(mZn)) {
            Log.e(TAG, "Calibration failed: missing face data");
            return;
        }

        // ── Bias & Scale（按实际安装映射修正） ──
        // 安装：sensor X→体Y, sensor Y→体-Z, sensor Z→体+X
        //   sensor X ±1g 在 face 2(Y↑) 和 face 3(Y↓)
        //   sensor Y ±1g 在 face 4(Z↑  -1g) 和 face 5(Z↓  +1g)
        //   sensor Z ±1g 在 face 0(X↑  +1g) 和 face 1(X↓  -1g)
        biasX = (mYp[0] + mYn[0]) / 2.0f;        // sensor X from Y faces
        biasY = (mZn[1] + mZp[1]) / 2.0f;        // sensor Y from Z faces
        biasZ = (mXp[2] + mXn[2]) / 2.0f;        // sensor Z from X faces

        float ampX = (mYp[0] - mYn[0]) / 2.0f;    // sensor X amp from Y faces
        float ampY = (mZn[1] - mZp[1]) / 2.0f;    // sensor Y amp from Z faces
        float ampZ = (mXp[2] - mXn[2]) / 2.0f;    // sensor Z amp from X faces

        scaleX = ampX > 100 ? IDEAL_RAW_PER_G / ampX : 1.0f;
        scaleY = ampY > 100 ? IDEAL_RAW_PER_G / ampY : 1.0f;
        scaleZ = ampZ > 100 ? IDEAL_RAW_PER_G / ampZ : 1.0f;

        hasBiasScale = true;

        // ── 轴旋转 ──
        // 将每个面的原始值用 bias/scale 修正，转物理值 (m/s²)
        float[] xp = corr(mXp[0], mXp[1], mXp[2]);
        float[] xn = corr(mXn[0], mXn[1], mXn[2]);
        float[] yp = corr(mYp[0], mYp[1], mYp[2]);
        float[] yn = corr(mYn[0], mYn[1], mYn[2]);
        float[] zp = corr(mZp[0], mZp[1], mZp[2]);
        float[] zn = corr(mZn[0], mZn[1], mZn[2]);

        // 体轴在传感器坐标系中的方向：
        // 体 X+ 朝上时，传感器读数为 +X_body 方向
        // 体 X- 朝上时，传感器读数为 -X_body 方向
        // 取平均归一化
        float[] bX = avgDir(normalize(xp), negate(normalize(xn)));
        float[] bY = avgDir(normalize(yp), negate(normalize(yn)));
        float[] bZ = avgDir(normalize(zp), negate(normalize(zn)));

        // 保留调试
        bodyXSx = bX[0]; bodyXSy = bX[1]; bodyXSz = bX[2];
        bodyYSx = bY[0]; bodyYSy = bY[1]; bodyYSz = bY[2];
        bodyZSx = bZ[0]; bodyZSy = bZ[1]; bodyZSz = bZ[2];

        // Gram-Schmidt 正交化（确保是纯旋转）
        bY = ortho(bY, bX);
        bZ = ortho(bZ, bX, bY);
        bZ = normalize(cross(bX, bY)); // 强制正交

        // 旋转矩阵 R_sensor→body: 列 = 体轴在传感器坐标系中的方向
        // R[0] = bX, R[1] = bY, R[2] = bZ
        // 旋转矩阵 R_sensor→body: 行 = 体轴在传感器坐标系中的方向
        // R[0] = bX (体 X 方向), R[1] = bY (体 Y 方向), R[2] = bZ (体 Z 方向)
        rotMatrix[0][0] = bX[0]; rotMatrix[0][1] = bX[1]; rotMatrix[0][2] = bX[2];
        rotMatrix[1][0] = bY[0]; rotMatrix[1][1] = bY[1]; rotMatrix[1][2] = bY[2];
        rotMatrix[2][0] = bZ[0]; rotMatrix[2][1] = bZ[1]; rotMatrix[2][2] = bZ[2];
        // 转四元数
        float[][] R = new float[][]{bX, bY, bZ};
        float trace = R[0][0] + R[1][1] + R[2][2];
        if (trace > 0) {
            float s = (float) Math.sqrt(1.0 + trace) * 2;
            rotQw = s / 4;
            rotQx = (R[1][2] - R[2][1]) / s;
            rotQy = (R[2][0] - R[0][2]) / s;
            rotQz = (R[0][1] - R[1][0]) / s;
        } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
            float s = (float) Math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
            rotQw = (R[1][2] - R[2][1]) / s;
            rotQx = s / 4;
            rotQy = (R[0][1] + R[1][0]) / s;
            rotQz = (R[0][2] + R[2][0]) / s;
        } else if (R[1][1] > R[2][2]) {
            float s = (float) Math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
            rotQw = (R[2][0] - R[0][2]) / s;
            rotQx = (R[0][1] + R[1][0]) / s;
            rotQy = s / 4;
            rotQz = (R[1][2] + R[2][1]) / s;
        } else {
            float s = (float) Math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
            rotQw = (R[0][1] - R[1][0]) / s;
            rotQx = (R[0][2] + R[2][0]) / s;
            rotQy = (R[1][2] + R[2][1]) / s;
            rotQz = s / 4;
        }
        hasRotation = true;

        Log.d(TAG, String.format("Bias/Scale: bias=(%.1f,%.1f,%.1f) scale=(%.4f,%.4f,%.4f)",
            biasX, biasY, biasZ, scaleX, scaleY, scaleZ));
        Log.d(TAG, String.format("BodyX in sensor: (%.4f,%.4f,%.4f)", bX[0], bX[1], bX[2]));
        Log.d(TAG, String.format("BodyY in sensor: (%.4f,%.4f,%.4f)", bY[0], bY[1], bY[2]));
        Log.d(TAG, String.format("BodyZ in sensor: (%.4f,%.4f,%.4f)", bZ[0], bZ[1], bZ[2]));
        Log.d(TAG, String.format("Rot q=(%.4f,%.4f,%.4f,%.4f)", rotQw, rotQx, rotQy, rotQz));
    }

    // ── 向量工具 ──

    private float[] faceAvg(int[] sx, int[] sy, int[] sz, int[] cnt, int face) {
        if (cnt[face] == 0) return new float[]{0,0,0};
        return new float[]{(float)sx[face]/cnt[face], (float)sy[face]/cnt[face], (float)sz[face]/cnt[face]};
    }

    private float[] corr(float rx, float ry, float rz) {
        float x = (rx - biasX) * scaleX * (9.80665f / IDEAL_RAW_PER_G);
        float y = (ry - biasY) * scaleY * (9.80665f / IDEAL_RAW_PER_G);
        float z = (rz - biasZ) * scaleZ * (9.80665f / IDEAL_RAW_PER_G);
        return new float[]{x, y, z};
    }

    private float[] normalize(float[] v) {
        float len = (float) Math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
        return len < 0.001f ? new float[]{0,0,0} : new float[]{v[0]/len, v[1]/len, v[2]/len};
    }

    private float[] negate(float[] v) { return new float[]{-v[0], -v[1], -v[2]}; }

    private float[] avgDir(float[] a, float[] b) {
        return normalize(new float[]{(a[0]+b[0])/2, (a[1]+b[1])/2, (a[2]+b[2])/2});
    }

    private float[] ortho(float[] v, float[] ref) {
        float dot = v[0]*ref[0] + v[1]*ref[1] + v[2]*ref[2];
        return normalize(new float[]{v[0]-dot*ref[0], v[1]-dot*ref[1], v[2]-dot*ref[2]});
    }

    private float[] ortho(float[] v, float[] r1, float[] r2) {
        return ortho(ortho(v, r1), r2);
    }

    private float[] cross(float[] a, float[] b) {
        return new float[]{
            a[1]*b[2] - a[2]*b[1],
            a[2]*b[0] - a[0]*b[2],
            a[0]*b[1] - a[1]*b[0]
        };
    }

    private boolean valid(float[] v) {
        return !Float.isNaN(v[0]) && !Float.isInfinite(v[0]) && Math.abs(v[0]) > 0.001f;
    }

    // ── 应用校准：correctRaw/correctToPhysical ──

    public void correctRaw(int rawX, int rawY, int rawZ, float[] out) {
        if (!hasBiasScale) { out[0]=rawX; out[1]=rawY; out[2]=rawZ; return; }
        out[0] = (rawX - biasX) * scaleX;
        out[1] = (rawY - biasY) * scaleY;
        out[2] = (rawZ - biasZ) * scaleZ;
    }

    public void correctToPhysical(int rawX, int rawY, int rawZ, float[] out) {
        float[] c = new float[3];
        correctRaw(rawX, rawY, rawZ, c);
        float s = 9.80665f / IDEAL_RAW_PER_G;
        out[0] = c[0] * s; out[1] = c[1] * s; out[2] = c[2] * s;
    }

    // ── 应用校准：轴旋转 ──

    /**
     * 将传感器坐标系中的向量旋转到体坐标系
     */
    public void rotateToBody(float sx, float sy, float sz, float[] out) {
        if (!hasRotation) { out[0]=sx; out[1]=sy; out[2]=sz; return; }
        float qw = rotQw, qx = rotQx, qy = rotQy, qz = rotQz;
        float vx =  qw * sx + qy * sz - qz * sy;
        float vy =  qw * sy - qx * sz + qz * sx;
        float vz =  qw * sz + qx * sy - qy * sx;
        float vw = -qx * sx - qy * sy - qz * sz;
        out[0] = vw * -qx + vx * qw + vy * -qz - vz * -qy;
        out[1] = vw * -qy - vx * -qz + vy * qw + vz * -qx;
        out[2] = vw * -qz + vx * -qy - vy * -qx + vz * qw;
    }

    /**
     * 将传感器四元数旋转到体坐标系四元数
     * q_body = q_rot_sensor_to_body * q_sensor
     */
    public void rotateQuaternion(float qsw, float qsx, float qsy, float qsz, float[] out) {
        if (!hasRotation) { out[0]=qsw; out[1]=qsx; out[2]=qsy; out[3]=qsz; return; }
        out[0] = rotQw * qsw - rotQx * qsx - rotQy * qsy - rotQz * qsz;
        out[1] = rotQw * qsx + rotQx * qsw + rotQy * qsz - rotQz * qsy;
        out[2] = rotQw * qsy - rotQx * qsz + rotQy * qsw + rotQz * qsx;
        out[3] = rotQw * qsz + rotQx * qsy - rotQy * qsx + rotQz * qsw;
        float n = (float) Math.sqrt(out[0]*out[0] + out[1]*out[1] + out[2]*out[2] + out[3]*out[3]);
        if (n > 0.0001f) { out[0]/=n; out[1]/=n; out[2]/=n; out[3]/=n; }
    }

    // ── 持久化 ──

    public void save(Context context) {
        context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE).edit()
            .putFloat("bias_x", biasX).putFloat("bias_y", biasY).putFloat("bias_z", biasZ)
            .putFloat("scale_x", scaleX).putFloat("scale_y", scaleY).putFloat("scale_z", scaleZ)
            .putFloat("rot_qw", rotQw).putFloat("rot_qx", rotQx)
            .putFloat("rot_qy", rotQy).putFloat("rot_qz", rotQz)
            .putFloat("rm_00", rotMatrix[0][0]).putFloat("rm_01", rotMatrix[0][1]).putFloat("rm_02", rotMatrix[0][2])
            .putFloat("rm_10", rotMatrix[1][0]).putFloat("rm_11", rotMatrix[1][1]).putFloat("rm_12", rotMatrix[1][2])
            .putFloat("rm_20", rotMatrix[2][0]).putFloat("rm_21", rotMatrix[2][1]).putFloat("rm_22", rotMatrix[2][2])
            .putFloat("gyro_corr", gyroCorrection)
            .putBoolean("calibrated", hasBiasScale).putBoolean("has_rotation", hasRotation)
            .apply();
        // 同时保存到文件（防止升级丢失）
        saveToFile(context);
        Log.d(TAG, "Calibration saved (bias/scale + axis rotation matrix)");
    }

    private void saveToFile(Context context) {
        try {
            java.io.File f = new java.io.File(context.getFilesDir(), "imu_calibration.xml");
            java.io.FileWriter fw = new java.io.FileWriter(f);
            fw.write("<?xml version='1.0' encoding='utf-8' standalone='yes' ?>\n<map>\n");
            fw.write(String.format("  <float name=\"bias_x\" value=\"%.1f\" />\n", biasX));
            fw.write(String.format("  <float name=\"bias_y\" value=\"%.1f\" />\n", biasY));
            fw.write(String.format("  <float name=\"bias_z\" value=\"%.1f\" />\n", biasZ));
            fw.write(String.format("  <float name=\"scale_x\" value=\"%.4f\" />\n", scaleX));
            fw.write(String.format("  <float name=\"scale_y\" value=\"%.4f\" />\n", scaleY));
            fw.write(String.format("  <float name=\"scale_z\" value=\"%.4f\" />\n", scaleZ));
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    fw.write(String.format("  <float name=\"rm_%d%d\" value=\"%.7f\" />\n", i, j, rotMatrix[i][j]));
            fw.write(String.format("  <boolean name=\"calibrated\" value=\"%s\" />\n", hasBiasScale));
            fw.write(String.format("  <boolean name=\"has_rotation\" value=\"%s\" />\n", hasRotation));
            fw.write(String.format("  <float name=\"gyro_corr\" value=\"%.6f\" />\n", gyroCorrection));
            fw.write("</map>\n");
            fw.close();
        } catch (Exception e) {
            Log.e(TAG, "saveToFile failed: " + e);
        }
    }

    public void loadFromFile(Context context) {
        try {
            java.io.File f = new java.io.File(context.getFilesDir(), "imu_calibration.xml");
            if (!f.exists()) return;
            // 直接用文件内容覆盖 SharedPreferences
            java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(f));
            StringBuilder sb = new StringBuilder();
            String line;
            while ((line = br.readLine()) != null) sb.append(line);
            br.close();
            String xml = sb.toString();
            // 解析浮点数
            biasX = parseFloatXml(xml, "bias_x");
            biasY = parseFloatXml(xml, "bias_y");
            biasZ = parseFloatXml(xml, "bias_z");
            scaleX = parseFloatXml(xml, "scale_x");
            scaleY = parseFloatXml(xml, "scale_y");
            scaleZ = parseFloatXml(xml, "scale_z");
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    rotMatrix[i][j] = parseFloatXml(xml, String.format("rm_%d%d", i, j));
            hasBiasScale = xml.contains("calibrated\" value=\"true");
            hasRotation = xml.contains("has_rotation\" value=\"true");
            gyroCorrection = parseFloatXml(xml, "gyro_corr");
            if (gyroCorrection == 0) gyroCorrection = 1.0f;
            Log.d(TAG, "Calibration loaded from file");
        } catch (Exception e) {
            Log.e(TAG, "loadFromFile failed: " + e);
        }
    }

    private float parseFloatXml(String xml, String key) {
        int idx = xml.indexOf(key + "\" value=\"");
        if (idx < 0) return 0;
        int start = idx + key.length() + 9;
        int end = xml.indexOf("\"", start);
        if (end < 0) return 0;
        try { return Float.parseFloat(xml.substring(start, end)); } catch (Exception e) { return 0; }
    }

    public boolean load(Context context) {
        SharedPreferences p = context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
        hasBiasScale = p.getBoolean("calibrated", false);
        if (!hasBiasScale) return false;
        biasX = p.getFloat("bias_x", 0); biasY = p.getFloat("bias_y", 0); biasZ = p.getFloat("bias_z", 0);
        scaleX = p.getFloat("scale_x", 1); scaleY = p.getFloat("scale_y", 1); scaleZ = p.getFloat("scale_z", 1);
        rotQw = p.getFloat("rot_qw", 1); rotQx = p.getFloat("rot_qx", 0);
        rotQy = p.getFloat("rot_qy", 0); rotQz = p.getFloat("rot_qz", 0);
        rotMatrix[0][0] = p.getFloat("rm_00", 1); rotMatrix[0][1] = p.getFloat("rm_01", 0); rotMatrix[0][2] = p.getFloat("rm_02", 0);
        rotMatrix[1][0] = p.getFloat("rm_10", 0); rotMatrix[1][1] = p.getFloat("rm_11", 1); rotMatrix[1][2] = p.getFloat("rm_12", 0);
        rotMatrix[2][0] = p.getFloat("rm_20", 0); rotMatrix[2][1] = p.getFloat("rm_21", 0); rotMatrix[2][2] = p.getFloat("rm_22", 1);
        hasRotation = p.getBoolean("has_rotation", false);
        gyroCorrection = p.getFloat("gyro_corr", 1.0f);
        if (gyroCorrection < 0.5f) gyroCorrection = 1.0f;  // 异常值保护
        return true;
    }

    public boolean hasCalibration() { return hasBiasScale; }
    public boolean isCalibrationComplete() { return calibrationComplete; }
    public boolean hasRotation() { return hasRotation; }
    public float getRotQw() { return rotQw; }

    /**
     * 用 3×3 旋转矩阵将传感器向量转换到体坐标系
     * v_body = rotMatrix * v_sensor
     */
    public void applyRotationMatrix(float sx, float sy, float sz, float[] out) {
        if (!hasRotation) { out[0]=sx; out[1]=sy; out[2]=sz; return; }
        out[0] = rotMatrix[0][0]*sx + rotMatrix[0][1]*sy + rotMatrix[0][2]*sz;
        out[1] = rotMatrix[1][0]*sx + rotMatrix[1][1]*sy + rotMatrix[1][2]*sz;
        out[2] = rotMatrix[2][0]*sx + rotMatrix[2][1]*sy + rotMatrix[2][2]*sz;
    }
    public float getRotQx() { return rotQx; }
    public float getRotQy() { return rotQy; }
    public float getRotQz() { return rotQz; }

    public String getResultSummary() {
        if (!hasBiasScale) return "未校准";
        String s = String.format("Bias: X%+.1f Y%+.1f Z%+.1f\nScale: X%.4f Y%.4f Z%.4f",
            biasX, biasY, biasZ, scaleX, scaleY, scaleZ);
        if (hasRotation) s += String.format("\nSensor→Body q=(%.3f,%.3f,%.3f,%.3f)", rotQw, rotQx, rotQy, rotQz);
        return s;
    }

    /** 从 accel scale 的几何平均推算 gyro 灵敏度修正系数（同芯片偏差） */
    public float getGyroScaleCorrection() {
        if (!hasBiasScale) return 1.0f;
        return (float) Math.cbrt(scaleX * scaleY * scaleZ);
    }

    // ── Gyro 比例校准 ──

    /** 开始采集陀螺仪比例校准（设备放平，点开始后匀速转90° */
    public void startGyroScaleCalib(long timestampNs) {
        gyroCalibStartNs = timestampNs;
        gyroCalibIntX = 0; gyroCalibIntY = 0; gyroCalibIntZ = 0;
    }

    /** 每帧积分陀螺仪数据（在校准期间调用） */
    public void addGyroScaleSample(float gx, float gy, float gz, float dtSec) {
        gyroCalibIntX += gx * dtSec;
        gyroCalibIntY += gy * dtSec;
        gyroCalibIntZ += gz * dtSec;
    }

    /** 结束校准：假设转了90°，计算比例修正 */
    public void finishGyroScaleCalib() {
        float totalRad = (float) Math.sqrt(gyroCalibIntX*gyroCalibIntX + gyroCalibIntY*gyroCalibIntY + gyroCalibIntZ*gyroCalibIntZ);
        float expectedRad = (float) (Math.PI / 2.0);  // 90°
        if (totalRad > 0.1f) {  // 至少转了~6°
            gyroCorrection = expectedRad / totalRad;
        }
    }

    public float getGyroCorrection() { return gyroCorrection; }
    public void setGyroCorrection(float c) { gyroCorrection = c; }
}
