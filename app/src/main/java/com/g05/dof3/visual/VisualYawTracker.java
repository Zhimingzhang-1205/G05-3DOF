package com.g05.dof3.visual;

import android.Manifest;
import android.content.pm.PackageManager;
import android.graphics.ImageFormat;
import android.hardware.camera2.*;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.HandlerThread;
import android.util.Log;
import android.view.Surface;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import org.opencv.video.Video;

import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;

/**
 * 轻量级视觉 Yaw 修正器
 *
 * 流程：
 *   Camera2 360x640 @ ~10fps → YUV → 灰度
 *   → FAST 角点 + KLT 光流跟踪
 *   → 帧间 Homography → 提取纯旋转 yaw
 *   → 累计视觉 yaw delta，供 IMU 偏置修正
 */
public class VisualYawTracker {

    private static final String TAG = "VisualYaw";

    static {
        try {
            System.loadLibrary("opencv_java4");
            Log.i(TAG, "OpenCV loaded");
        } catch (Exception e) {
            Log.e(TAG, "OpenCV load failed", e);
        }
    }
    private static final int CAM_W = 360;
    private static final int CAM_H = 640;

    // 特征跟踪参数
    private static final int MAX_FEATURES = 200;
    private static final int MIN_FEATURES = 30;
    private static final int KLT_WIN = 21;
    private static final int KLT_LEVELS = 3;
    private static final TermCriteria KLT_TC = new TermCriteria(TermCriteria.COUNT | TermCriteria.EPS, 30, 0.01);

    // 状态
    private boolean running = false;
    private Mat prevGray;
    private List<Point> prevPoints;
    private float visualYawDeg = 0;      // 累计视觉 yaw (度)
    private float visualYawDelta = 0;    // 上次查询以来的增量
    private long lastQueryNs = 0;
    private int frameIdx = 0;

    // Camera2
    private CameraManager cameraManager;
    private CameraDevice camera;
    private ImageReader imageReader;
    private Surface previewSurface;  // 可选的预览 Surface
    private HandlerThread camThread;
    private Handler camHandler;
    private String camId;

    public interface YawCallback {
        /** @param visualYawDeg 累计视觉 yaw (度), @param deltaDeg 上次查询以来增量 */
        void onVisualYaw(float visualYawDeg, float deltaDeg);
    }
    private YawCallback callback;

    private final Runnable cameraOpenTask = new Runnable() {
        @Override public void run() { openCamera(); }
    };

    public VisualYawTracker(CameraManager mgr) {
        this.cameraManager = mgr;
    }

    public void setCallback(YawCallback cb) { this.callback = cb; }

    /** 设置预览 Surface（可选，用于左上角小窗显示） */
    public void setPreviewSurface(Surface surface) {
        this.previewSurface = surface;
    }

    /** 启动摄像头 + 视觉跟踪 */
    public void start() {
        if (running) return;
        running = true;
        frameIdx = 0;
        visualYawDeg = 0;
        visualYawDelta = 0;
        lastQueryNs = 0;

        camThread = new HandlerThread("VisYawCam");
        camThread.start();
        camHandler = new Handler(camThread.getLooper());
        camHandler.post(cameraOpenTask);

        Log.i(TAG, "VisualYawTracker started");
    }

    /** 停止 */
    public void stop() {
        running = false;
        closeCamera();
        if (camThread != null) { camThread.quitSafely(); camThread = null; }
        if (prevGray != null) { prevGray.release(); prevGray = null; }
        prevPoints = null;
        Log.i(TAG, "VisualYawTracker stopped");
    }

    /** 查询视觉 yaw 增量（度），查询后归零 */
    public float queryYawDelta() {
        float d = visualYawDelta;
        visualYawDelta = 0;
        lastQueryNs = System.nanoTime();
        return d;
    }

    public boolean isRunning() { return running; }

    // ── Camera2 ──

    private void openCamera() {
        try {
            camId = cameraManager.getCameraIdList()[0];
            imageReader = ImageReader.newInstance(CAM_W, CAM_H, ImageFormat.YUV_420_888, 2);
            imageReader.setOnImageAvailableListener(this::onImage, camHandler);

            cameraManager.openCamera(camId, new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice c) {
                    camera = c;
                    startPreview();
                }
                @Override public void onDisconnected(CameraDevice c) { c.close(); }
                @Override public void onError(CameraDevice c, int e) { c.close(); }
            }, camHandler);
        } catch (Exception e) {
            Log.e(TAG, "openCamera failed", e);
        }
    }

    private void startPreview() {
        try {
            Surface imageSurface = imageReader.getSurface();
            List<Surface> surfaces = new ArrayList<>();
            surfaces.add(imageSurface);
            if (previewSurface != null) surfaces.add(previewSurface);

            CaptureRequest.Builder b = camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(imageSurface);
            if (previewSurface != null) b.addTarget(previewSurface);
            // 降低帧率到 10fps 省功耗
            b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, new android.util.Range<>(5, 10));
            camera.createCaptureSession(surfaces,
                new CameraCaptureSession.StateCallback() {
                    @Override public void onConfigured(CameraCaptureSession s) {
                        try { s.setRepeatingRequest(b.build(), null, camHandler); }
                        catch (CameraAccessException e) { Log.e(TAG, "preview", e); }
                    }
                    @Override public void onConfigureFailed(CameraCaptureSession s) {}
                }, camHandler);
        } catch (Exception e) {
            Log.e(TAG, "startPreview", e);
        }
    }

    private void closeCamera() {
        if (camera != null) { camera.close(); camera = null; }
        if (imageReader != null) { imageReader.close(); imageReader = null; }
    }

    // ── 帧处理 ──

    private void onImage(ImageReader reader) {
        Image img = reader.acquireLatestImage();
        if (img == null) return;

        ByteBuffer yBuf = img.getPlanes()[0].getBuffer();
        byte[] yData = new byte[yBuf.remaining()];
        yBuf.get(yData);
        img.close();

        if (frameIdx % 3 != 0) { frameIdx++; return; } // ~3fps 处理
        frameIdx++;

        Mat gray = new Mat(CAM_H, CAM_W, CvType.CV_8UC1);
        gray.put(0, 0, yData);

        processFrame(gray);
        gray.release();
    }

    private synchronized void processFrame(Mat gray) {
        if (prevGray == null || prevPoints == null || prevPoints.isEmpty()) {
            detectNewPoints(gray);
            prevGray = gray.clone();
            return;
        }

        // KLT 光流跟踪
        MatOfPoint2f prevPts = new MatOfPoint2f();
        prevPts.fromList(prevPoints);
        MatOfPoint2f nextPts = new MatOfPoint2f();
        MatOfByte status = new MatOfByte();
        MatOfFloat err = new MatOfFloat();

        Video.calcOpticalFlowPyrLK(prevGray, gray, prevPts, nextPts,
            status, err, new Size(KLT_WIN, KLT_WIN), KLT_LEVELS, KLT_TC);

        List<Point> goodPrev = new ArrayList<>();
        List<Point> goodCurr = new ArrayList<>();
        Point[] np = nextPts.toArray();
        byte[] st = status.toArray();
        for (int i = 0; i < st.length && i < prevPoints.size(); i++) {
            if (st[i] == 1) {
                goodPrev.add(prevPoints.get(i));
                goodCurr.add(np[i]);
            }
        }

        // Homography → 提取旋转 yaw
        if (goodPrev.size() >= 8) {
            MatOfPoint2f gpMat = new MatOfPoint2f();
            MatOfPoint2f gcMat = new MatOfPoint2f();
            gpMat.fromList(goodPrev);
            gcMat.fromList(goodCurr);

            Mat H = Calib3d.findHomography(gpMat, gcMat, Calib3d.RANSAC, 3.0);
            if (H != null && !H.empty() && H.rows() == 3) {
                // 从 Homography 提取旋转分量
                // H ≈ K * R * K⁻¹，对于垂直抬头：yaw ≈ atan2(H[0][1], H[0][0])
                // 简化：yaw = asin(-H[0][1]) (小角度)
                double yawRad = Math.atan2(H.get(0, 1)[0], H.get(0, 0)[0]);
                float yawDeg = (float) Math.toDegrees(yawRad);

                // 累计视觉 yaw
                if (Math.abs(yawDeg) < 5.0f) { // 过滤异常跳变
                    visualYawDeg += yawDeg;
                    visualYawDelta += yawDeg;
                }
            }
        }

        // 检测新点补全
        if (goodCurr.size() < MIN_FEATURES) {
            detectNewPoints(gray);
        } else {
            prevPoints = goodCurr;
            prevGray = gray.clone();
        }
    }

    private void detectNewPoints(Mat gray) {
        List<Point> pts = new ArrayList<>();
        Mat mask = new Mat(gray.size(), CvType.CV_8UC1, new Scalar(255));
        if (prevPoints != null && !prevPoints.isEmpty()) {
            for (Point p : prevPoints) {
                Imgproc.circle(mask, p, 10, new Scalar(0), -1);
            }
        }

        MatOfPoint keyPts = new MatOfPoint();
        // FAST 角点
        MatOfKeyPoint kp = new MatOfKeyPoint();
        org.opencv.features2d.FastFeatureDetector fast =
            org.opencv.features2d.FastFeatureDetector.create(25);
        fast.detect(gray, kp, mask);
        List<org.opencv.core.KeyPoint> kpList = kp.toList();

        int max = Math.min(kpList.size(), MAX_FEATURES);
        for (int i = 0; i < max; i++) {
            pts.add(kpList.get(i).pt);
        }

        if (pts.size() >= MIN_FEATURES || prevPoints == null) {
            prevPoints = pts;
            prevGray = gray.clone();
        }
    }
}
