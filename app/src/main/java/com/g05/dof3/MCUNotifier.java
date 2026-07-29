package com.g05.dof3;

import android.util.Log;
import java.lang.reflect.Method;

/**
 * MCU 通知管理器 — 通过系统服务 ai_glasses_mcu 控制 IMU 流
 *
 * 指令：
 *   TASK_START_REC = 2  开始 IMU 数据流
 *   TASK_STOP_REC  = 3  停止 IMU 数据流
 */
public class MCUNotifier {

    private static final String TAG = "MCUNotifier";
    private static final String AI_GLASSES_MCU_SERVICE = "ai_glasses_mcu";

    public static final int TASK_START_REC = 2;
    public static final int TASK_STOP_REC = 3;

    private Object mMcuManager;
    private Method mSendCommandMethod;
    private boolean isInitialized = false;

    public interface MCUCallback {
        void onMCUSent(boolean success, int cmdId);
    }

    private MCUCallback callback;

    public void setCallback(MCUCallback callback) {
        this.callback = callback;
    }

    public void init() {
        try {
            Class<?> smClass = Class.forName("android.os.ServiceManager");
            Method getService = smClass.getDeclaredMethod("getService", String.class);
            Object binder = getService.invoke(null, AI_GLASSES_MCU_SERVICE);

            Log.d(TAG, "ServiceManager.getService(" + AI_GLASSES_MCU_SERVICE + ") binder=" + binder);

            if (binder == null) {
                Log.w(TAG, "ai_glasses_mcu binder is null");
                isInitialized = false;
                return;
            }

            Class<?> stubClass = Class.forName("android.app.IAiGlassesMcuService$Stub");
            Method asInterface = stubClass.getDeclaredMethod("asInterface", android.os.IBinder.class);
            mMcuManager = asInterface.invoke(null, binder);

            if (mMcuManager == null) {
                Log.w(TAG, "IAiGlassesMcuService is null");
                isInitialized = false;
                return;
            }

            mSendCommandMethod = mMcuManager.getClass().getMethod("sendCommand", int.class, int.class);
            isInitialized = true;
            Log.d(TAG, "MCUNotifier initialized");

        } catch (Throwable t) {
            Log.e(TAG, "initMcuManager failed: " + t);
            isInitialized = false;
        }
    }

    public boolean sendCommand(int cmdId) {
        if (!isInitialized) init();
        if (!isInitialized || mMcuManager == null || mSendCommandMethod == null) {
            if (callback != null) callback.onMCUSent(false, cmdId);
            return false;
        }

        try {
            Object result = mSendCommandMethod.invoke(mMcuManager, cmdId, 0);
            int ret = result instanceof Integer ? (Integer) result : -9999;
            boolean success = (ret == 0);
            Log.d(TAG, "sendCommand cmdId=" + cmdId + " ret=" + ret + " success=" + success);
            if (callback != null) callback.onMCUSent(success, cmdId);
            return success;
        } catch (Throwable t) {
            Log.e(TAG, "sendCommand invoke failed: " + t);
            if (callback != null) callback.onMCUSent(false, cmdId);
            return false;
        }
    }

    public boolean notifyStart() { return sendCommand(TASK_START_REC); }
    public boolean notifyStop()  { return sendCommand(TASK_STOP_REC); }
    public boolean isInitialized() { return isInitialized; }
}
