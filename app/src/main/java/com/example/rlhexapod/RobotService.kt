package com.example.rlhexapod

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.net.wifi.WifiManager
import android.os.BatteryManager
import android.os.Build
import android.os.IBinder
import android.os.PowerManager
import android.util.Log
import androidx.core.app.NotificationCompat
import androidx.core.app.ServiceCompat
import com.example.rlhexapod.control.ControlLoop
import com.example.rlhexapod.control.Supervisor
import com.example.rlhexapod.imu.ImuReader
import com.example.rlhexapod.robot.GoldenReplay
import com.example.rlhexapod.robot.Motion
import com.example.rlhexapod.robot.OnnxPolicy
import com.example.rlhexapod.robot.RobotConfig
import com.example.rlhexapod.servo.MaestroLink
import com.example.rlhexapod.web.WebServer
import kotlin.concurrent.thread

/** Keeps the control loop, sensors, USB and web server alive in the foreground, or Android throttles the loop. */
class RobotService : Service() {
    @Volatile var supervisor: Supervisor? = null
        private set

    @Volatile var startError: String? = null
        private set

    private var imu: ImuReader? = null
    private var link: MaestroLink? = null
    private var loop: ControlLoop? = null
    private var web: WebServer? = null
    private var policy: OnnxPolicy? = null
    private var wakeLock: PowerManager.WakeLock? = null
    private var wifiLock: WifiManager.WifiLock? = null

    override fun onCreate() {
        super.onCreate()
        instance = this
        ServiceCompat.startForeground(
            this,
            NOTIFICATION_ID,
            buildNotification(),
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE else 0,
        )
        acquireLocks()
        thread(name = "robot-start") { startRobot() }
    }

    // Not sticky: after a crash the robot stays limp until someone opens the app.
    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int) = START_NOT_STICKY

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onDestroy() {
        web?.stopServing()
        loop?.stop()
        imu?.stop()
        link?.stop()
        policy?.close()
        wifiLock?.takeIf { it.isHeld }?.release()
        wakeLock?.takeIf { it.isHeld }?.release()
        instance = null
        super.onDestroy()
    }

    fun scanUsb() {
        link?.scan()
    }

    private fun startRobot() {
        try {
            val cfg = RobotConfig.parse(assetText("robot_config.json"))
            val motion = Motion.parse(assetText("motion.json"))
            val model = assets.open("policy.onnx").use { it.readBytes() }
            val onnx = OnnxPolicy(model, cfg.obsSize).also { policy = it }
            val prefs = getSharedPreferences("robot", Context.MODE_PRIVATE)
            val usb = MaestroLink(this).also { link = it }
            val sensors = ImuReader(this).also { imu = it }
            val sup = Supervisor(
                cfg, motion, onnx, usb, sensors,
                store = { json -> prefs.edit().putString("calibration", json).apply() },
                savedCalibration = prefs.getString("calibration", null),
            )
            supervisor = sup
            sensors.start()
            usb.start()
            loop = ControlLoop(sup, cfg.controlHz).also { it.start() }
            web = WebServer(PORT, assetText("web/index.html"), sup, ::batteryPercent).also { it.startServing() }

            // The golden test must pass before anything is sent to a servo: until then the supervisor sends only zeros.
            try {
                val result = OnnxPolicy(model, cfg.obsSize).use { replayPolicy ->
                    GoldenReplay.run(assetText("golden_test.json"), cfg, motion, replayPolicy)
                }
                Log.i(TAG, "Golden test: ok=${result.ok} worst=${result.worst} limits=${result.limits}")
                sup.setGolden(result)
            } catch (t: Throwable) {
                Log.e(TAG, "Golden test couldn't run", t)
                sup.setGoldenError(t.toString())
            }
        } catch (t: Throwable) {
            Log.e(TAG, "Couldn't start", t)
            startError = t.toString()
        }
    }

    private fun assetText(name: String) = assets.open(name).bufferedReader().use { it.readText() }

    private fun batteryPercent() =
        getSystemService(BatteryManager::class.java).getIntProperty(BatteryManager.BATTERY_PROPERTY_CAPACITY)

    private fun acquireLocks() {
        wakeLock = getSystemService(PowerManager::class.java)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "rlhexapod:control")
            .apply {
                setReferenceCounted(false)
                acquire()
            }
        // Wi-Fi power saving can hold packets back longer than the 300 ms dead-man allows.
        val wifiMode = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            WifiManager.WIFI_MODE_FULL_LOW_LATENCY
        } else {
            @Suppress("DEPRECATION")
            WifiManager.WIFI_MODE_FULL_HIGH_PERF
        }
        wifiLock = applicationContext.getSystemService(WifiManager::class.java)
            .createWifiLock(wifiMode, "rlhexapod:keys")
            .apply {
                setReferenceCounted(false)
                acquire()
            }
    }

    private fun buildNotification(): Notification {
        getSystemService(NotificationManager::class.java).createNotificationChannel(
            NotificationChannel(CHANNEL_ID, getString(R.string.notification_channel), NotificationManager.IMPORTANCE_LOW),
        )
        val open = PendingIntent.getActivity(
            this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE,
        )
        return NotificationCompat.Builder(this, CHANNEL_ID)
            .setSmallIcon(R.drawable.ic_launcher_foreground)
            .setContentTitle(getString(R.string.app_name))
            .setContentText(getString(R.string.notification_text, PORT))
            .setContentIntent(open)
            .setOngoing(true)
            .build()
    }

    companion object {
        const val PORT = 8080
        private const val TAG = "RobotService"
        private const val NOTIFICATION_ID = 1
        private const val CHANNEL_ID = "robot"

        @Volatile var instance: RobotService? = null
            private set
    }
}
