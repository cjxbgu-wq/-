package com.nvshen.chmp4

import android.app.Notification
import android.app.PendingIntent
import android.app.Service
import android.content.Intent
import android.os.IBinder
import androidx.core.app.NotificationCompat

/**
 * 只负责让运行中的虚拟相机进程保持前台优先级。
 *
 * 解码循环本身仍由进程内单例 VCamManager 持有；切到第三方相机后，本服务避免
 * Android 把缓存进程冻结，从而保证共享内存里的视频帧持续更新和循环。
 * 不在这里恢复/重启相机注入：进程被系统杀死后共享内存 inode 的映射状态无法
 * 安全恢复，应由用户重新启动，而不是留下一个没有画面的前台通知。
 */
class VcamStreamService : Service() {

    companion object {
        private const val NOTIFICATION_ID = 3
        private const val ACTION_STOP = "com.nvshen.chmp4.action.STOP_VCAM"
    }

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {
            VCamManager.current?.stop()
            stopForeground(STOP_FOREGROUND_REMOVE)
            stopSelf()
            return START_NOT_STICKY
        }
        startForeground(NOTIFICATION_ID, buildNotification())
        return START_NOT_STICKY
    }

    private fun buildNotification(): Notification {
        val pendingIntent = PendingIntent.getActivity(
            this,
            1,
            Intent(this, MainActivity::class.java),
            PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE
        )
        val stopIntent = PendingIntent.getService(
            this,
            2,
            Intent(this, VcamStreamService::class.java).setAction(ACTION_STOP),
            PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE
        )
        return NotificationCompat.Builder(this, App.CHANNEL_ID)
            .setContentTitle("虚拟摄像头运行中")
            .setContentText("视频循环解码与相机替换保持活跃")
            .setSmallIcon(android.R.drawable.ic_menu_camera)
            .setOngoing(true)
            .setContentIntent(pendingIntent)
            .addAction(
                android.R.drawable.ic_menu_close_clear_cancel,
                "停止虚拟相机",
                stopIntent
            )
            .build()
    }

    override fun onTaskRemoved(rootIntent: Intent?) {
        // 从最近任务划掉界面时，前台服务和解码任务必须继续存活。
        super.onTaskRemoved(rootIntent)
    }

    override fun onDestroy() {
        // 只由“停止虚拟相机”按钮或通知动作来停止解码；系统回收服务不能主动清帧。
        super.onDestroy()
    }
}
