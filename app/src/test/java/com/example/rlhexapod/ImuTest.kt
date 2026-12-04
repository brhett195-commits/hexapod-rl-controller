package com.example.rlhexapod

import com.example.rlhexapod.imu.GyroBias
import com.example.rlhexapod.imu.ImuMath
import com.example.rlhexapod.imu.Mount
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ImuTest {
    private val scratch = DoubleArray(3)

    private fun gravity(x: Double, y: Double, z: Double, mount: Mount = Mount()): DoubleArray {
        val body = DoubleArray(3)
        ImuMath.gravityB(doubleArrayOf(x, y, z), mount, scratch, body)
        return body
    }

    // Android reads +9.81 on the axis pointing up.
    @Test
    fun flatIsZeroZeroMinusOne() {
        assertArrayEquals(doubleArrayOf(0.0, 0.0, -1.0), gravity(0.0, 0.0, 9.81), 1e-9)
    }

    @Test
    fun noseDownIsGravityXPositive() {
        // Top of the phone (the robot's front) points down, so phone y reads -9.81.
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 0.0), gravity(0.0, -9.81, 0.0), 1e-9)
    }

    @Test
    fun leftSideDownIsGravityYPositive() {
        // The robot's left is the phone's -x. Left down means phone +x points up, so phone x reads +9.81.
        assertArrayEquals(doubleArrayOf(0.0, 1.0, 0.0), gravity(9.81, 0.0, 0.0), 1e-9)
    }

    @Test
    fun theBriefsDefaultMount() {
        val body = DoubleArray(3)
        Mount().rotate(doubleArrayOf(1.0, 2.0, 3.0), body)
        // body_x = phone_y, body_y = -phone_x, body_z = phone_z
        assertArrayEquals(doubleArrayOf(2.0, -1.0, 3.0), body, 1e-12)
    }

    @Test
    fun turningLeftIsGyroZPositive() {
        val body = DoubleArray(3)
        ImuMath.gyro(doubleArrayOf(0.0, 0.0, 0.5), DoubleArray(3), Mount(), scratch, body)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.5), body, 1e-12)
    }

    @Test
    fun gyroBiasComesOffBeforeTheRotation() {
        val body = DoubleArray(3)
        ImuMath.gyro(doubleArrayOf(0.1, 0.2, 0.3), doubleArrayOf(0.1, 0.2, 0.3), Mount(), scratch, body)
        assertArrayEquals(DoubleArray(3), body, 1e-12)
    }

    @Test
    fun stillAccelerometerIsPlusOneUp() {
        val body = DoubleArray(3)
        ImuMath.acc(doubleArrayOf(0.0, 0.0, 9.81), Mount(), scratch, body)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 1.0), body, 1e-12)
    }

    @Test
    fun noGravityReadingYetKeepsTheLastOne() {
        val body = doubleArrayOf(0.0, 0.0, -1.0)
        ImuMath.gravityB(DoubleArray(3), Mount(), scratch, body)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, -1.0), body, 0.0)
    }

    @Test
    fun everyMountIsATrueRotation() {
        val axes = listOf(1, -1, 2, -2, 3, -3)
        for (front in axes) for (left in axes) {
            val m = Mount(front, left)
            if (!m.valid) continue
            val x = DoubleArray(3)
            val y = DoubleArray(3)
            val z = DoubleArray(3)
            m.rotate(doubleArrayOf(1.0, 0.0, 0.0), x)
            m.rotate(doubleArrayOf(0.0, 1.0, 0.0), y)
            m.rotate(doubleArrayOf(0.0, 0.0, 1.0), z)
            val det = x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0]) + x[2] * (y[0] * z[1] - y[1] * z[0])
            assertEquals("Mount($front, $left)", 1.0, det, 1e-12)
        }
    }

    @Test
    fun sameAxisTwiceIsRefused() {
        assertFalse(Mount(2, -2).valid)
        assertFalse(Mount(1, 1).valid)
    }

    @Test
    fun biasAveragesOverTwoSeconds() {
        val b = GyroBias()
        var t = 0L
        var v = 0.01
        while (!b.ready) {
            b.add(v, -v, 0.02, t)
            v = -v + 0.02 // alternates 0.01 and 0.01, a constant with a little arithmetic noise
            t += 5_000_000L
        }
        assertTrue(t >= 2_000_000_000L)
        assertEquals(0.01, b.bias[0], 1e-6)
        assertEquals(-0.01, b.bias[1], 0.021)
        assertEquals(0.02, b.bias[2], 1e-9)
    }

    @Test
    fun movingRestartsTheTwoSeconds() {
        val b = GyroBias()
        var t = 0L
        repeat(300) {
            b.add(0.0, 0.0, 0.0, t)
            t += 5_000_000L
        }
        assertFalse(b.ready)
        b.add(1.0, 0.0, 0.0, t) // picked up
        repeat(300) {
            t += 5_000_000L
            b.add(0.0, 0.0, 0.0, t)
        }
        assertFalse("Only 1.5 s still since it moved", b.ready)
        repeat(120) {
            t += 5_000_000L
            b.add(0.0, 0.0, 0.0, t)
        }
        assertTrue(b.ready)
    }
}
