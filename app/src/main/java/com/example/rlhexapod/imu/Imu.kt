package com.example.rlhexapod.imu

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/** One reading, all in the robot's body frame (x forward, y left, z up). */
class ImuSample {
    val gravityB = doubleArrayOf(0.0, 0.0, -1.0)
    val gyro = DoubleArray(3)
    val acc = doubleArrayOf(0.0, 0.0, 1.0)
    /** How old the stalest sensor's value is. */
    var ageNs = Long.MAX_VALUE
}

class SensorInfo(val present: Boolean, val name: String, val vendor: String, val hz: Double)

class SensorsInfo(
    val gyro: SensorInfo,
    val gravity: SensorInfo,
    val accel: SensorInfo,
    val biasReady: Boolean,
    val biasStatus: String,
    val bias: DoubleArray,
)

interface ImuSource {
    fun read(into: ImuSample, nowNs: Long)
    fun info(): SensorsInfo
    fun recalibrateGyro()
    var mount: Mount
}

/**
 * How the phone sits on the robot. The phone's frame is x right, y top of screen, z out of the screen.
 * Each axis is 1, 2 or 3 for phone x, y, z, negative when reversed. Up comes from the other two, so
 * this is always a true rotation. Default: flat, screen up, top of the phone toward the robot's front.
 */
data class Mount(val front: Int = 2, val left: Int = -1) {
    val valid get() = abs(front) in 1..3 && abs(left) in 1..3 && abs(front) != abs(left)

    private val rows: Array<DoubleArray> = run {
        val x = axis(front)
        val y = axis(left)
        arrayOf(x, y, cross(x, y))
    }

    /** Phone frame to body frame. */
    fun rotate(phone: DoubleArray, body: DoubleArray) {
        for (r in 0 until 3) {
            val row = rows[r]
            body[r] = row[0] * phone[0] + row[1] * phone[1] + row[2] * phone[2]
        }
    }

    private companion object {
        fun axis(a: Int) = DoubleArray(3).also { if (abs(a) in 1..3) it[abs(a) - 1] = if (a > 0) 1.0 else -1.0 }
        fun cross(a: DoubleArray, b: DoubleArray) = doubleArrayOf(
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        )
    }
}

object ImuMath {
    private const val G = 9.81

    /** gravity_b = -gravity / |gravity|, negated: level is (0, 0, -1), while Android reads +9.81 on the axis pointing up. */
    fun gravityB(raw: DoubleArray, mount: Mount, scratch: DoubleArray, body: DoubleArray) {
        val norm = sqrt(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2])
        if (norm < 1e-6) return // no reading yet: keep the last good one
        for (i in 0 until 3) scratch[i] = -raw[i] / norm
        mount.rotate(scratch, body)
    }

    fun acc(raw: DoubleArray, mount: Mount, scratch: DoubleArray, body: DoubleArray) {
        for (i in 0 until 3) scratch[i] = raw[i] / G
        mount.rotate(scratch, body)
    }

    fun gyro(raw: DoubleArray, bias: DoubleArray, mount: Mount, scratch: DoubleArray, body: DoubleArray) {
        for (i in 0 until 3) scratch[i] = raw[i] - bias[i]
        mount.rotate(scratch, body)
    }
}

/** Averages the gyro for 2 s while still. If it moves, the 2 s start over. */
class GyroBias(private val windowNs: Long = 2_000_000_000L, private val stillRangeRadS: Double = 0.1) {
    private val sum = DoubleArray(3)
    private val low = DoubleArray(3)
    private val high = DoubleArray(3)
    private var count = 0
    private var startedAt = 0L
    private var collecting = true

    val bias = DoubleArray(3)
    var ready = false
        private set
    var restarts = 0
        private set

    fun restart() {
        collecting = true
        ready = false
        restarts = 0
        count = 0
    }

    fun add(x: Double, y: Double, z: Double, nowNs: Long) {
        if (!collecting) return
        if (count == 0) {
            startedAt = nowNs
            sum.fill(0.0)
            low.fill(Double.MAX_VALUE)
            high.fill(-Double.MAX_VALUE)
        }
        val v = doubleArrayOf(x, y, z)
        for (i in 0 until 3) {
            sum[i] += v[i]
            low[i] = min(low[i], v[i])
            high[i] = max(high[i], v[i])
            if (high[i] - low[i] > stillRangeRadS) {
                count = 0
                restarts++
                return
            }
        }
        count++
        if (nowNs - startedAt >= windowNs) {
            for (i in 0 until 3) bias[i] = sum[i] / count
            collecting = false
            ready = true
        }
    }
}
