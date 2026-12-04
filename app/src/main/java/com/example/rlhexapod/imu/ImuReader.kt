package com.example.rlhexapod.imu

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.os.Process

/** Reads the sensors at the fastest rate. The callbacks only store the latest value. */
class ImuReader(context: Context) : ImuSource, SensorEventListener {
    private val manager = context.getSystemService(SensorManager::class.java)
    private val gyroSensor = manager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val gravitySensor = manager.getDefaultSensor(Sensor.TYPE_GRAVITY)
    private val accelSensor = manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)

    private class Latest {
        val raw = DoubleArray(3)
        var at = 0L
        var seen = false
        var count = 0
        var windowStart = 0L
        var hz = 0.0
    }

    private val lock = Any()
    private val gyro = Latest()
    private val gravity = Latest()
    private val accel = Latest()
    private val bias = GyroBias()

    private val scratch = DoubleArray(3)
    private val gyroRaw = DoubleArray(3)
    private val gravityRaw = DoubleArray(3)
    private val accelRaw = DoubleArray(3)
    private val biasCopy = DoubleArray(3)

    private var thread: HandlerThread? = null

    @Volatile override var mount = Mount()

    fun start() {
        val t = HandlerThread("imu", Process.THREAD_PRIORITY_URGENT_DISPLAY).also { it.start() }
        thread = t
        val handler = Handler(t.looper)
        for (sensor in listOfNotNull(gyroSensor, gravitySensor, accelSensor)) {
            manager.registerListener(this, sensor, SensorManager.SENSOR_DELAY_FASTEST, handler)
        }
    }

    fun stop() {
        manager.unregisterListener(this)
        thread?.quitSafely()
        thread = null
    }

    override fun onSensorChanged(event: SensorEvent) {
        val now = System.nanoTime()
        val latest = when (event.sensor.type) {
            Sensor.TYPE_GYROSCOPE -> gyro
            Sensor.TYPE_GRAVITY -> gravity
            Sensor.TYPE_ACCELEROMETER -> accel
            else -> return
        }
        synchronized(lock) {
            for (i in 0 until 3) latest.raw[i] = event.values[i].toDouble()
            latest.at = now
            latest.seen = true
            latest.count++
            if (latest.windowStart == 0L) latest.windowStart = now
            val elapsed = now - latest.windowStart
            if (elapsed >= 1_000_000_000L) {
                latest.hz = latest.count * 1e9 / elapsed
                latest.count = 0
                latest.windowStart = now
            }
            if (latest === gyro) bias.add(latest.raw[0], latest.raw[1], latest.raw[2], now)
        }
    }

    override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) = Unit

    override fun read(into: ImuSample, nowNs: Long) {
        val stalest: Long
        val accelSeen: Boolean
        synchronized(lock) {
            gyro.raw.copyInto(gyroRaw)
            gravity.raw.copyInto(gravityRaw)
            accel.raw.copyInto(accelRaw)
            bias.bias.copyInto(biasCopy)
            accelSeen = accel.seen
            stalest = if (gyro.seen && gravity.seen && accel.seen) minOf(gyro.at, gravity.at, accel.at) else 0L
        }
        val m = mount
        ImuMath.gravityB(gravityRaw, m, scratch, into.gravityB)
        ImuMath.gyro(gyroRaw, biasCopy, m, scratch, into.gyro)
        if (accelSeen) ImuMath.acc(accelRaw, m, scratch, into.acc)
        into.ageNs = if (stalest == 0L) Long.MAX_VALUE else nowNs - stalest
    }

    override fun recalibrateGyro() {
        synchronized(lock) { bias.restart() }
    }

    override fun info(): SensorsInfo = synchronized(lock) {
        val now = System.nanoTime()
        SensorsInfo(
            gyro = describe(gyroSensor, gyro, now),
            gravity = describe(gravitySensor, gravity, now),
            accel = describe(accelSensor, accel, now),
            biasReady = bias.ready,
            biasStatus = when {
                gyroSensor == null -> "No gyroscope"
                bias.ready -> "Done"
                bias.restarts > 0 -> "Waiting: the phone is moving. Keep it still for 2 s."
                else -> "Averaging for 2 s: keep the phone still"
            },
            bias = bias.bias.copyOf(),
        )
    }

    private fun describe(sensor: Sensor?, latest: Latest, now: Long) = SensorInfo(
        present = sensor != null,
        name = sensor?.name ?: "",
        vendor = sensor?.vendor ?: "",
        // A sensor that has stopped has no rate, whatever it last measured.
        hz = if (latest.seen && now - latest.at < 1_000_000_000L) latest.hz else 0.0,
    )
}
