package com.example.rlhexapod

import com.example.rlhexapod.robot.Controller
import com.example.rlhexapod.robot.GoldenReplay
import com.example.rlhexapod.robot.Policy
import com.example.rlhexapod.robot.pulseUs
import com.example.rlhexapod.robot.quarterUs
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Everything in the port except the network itself, which onnxruntime-android can't run in a local JVM:
 * the recorded actions stand in for it. app/src/androidTest runs the same replay with the real model.
 */
class ControllerGoldenTest {
    private class RecordedPolicy(golden: String) : Policy {
        private val actions = JSONObject(golden).getJSONArray("steps").let { steps ->
            (0 until steps.length()).map { steps.getJSONObject(it) }
                .filter { step -> (0 until 3).any { step.getJSONArray("command").getDouble(it) != 0.0 } }
                .map { step -> step.getJSONArray("action").let { a -> FloatArray(a.length()) { a.getDouble(it).toFloat() } } }
        }
        var calls = 0

        override fun run(obs: FloatArray, action: FloatArray) {
            actions[calls++].copyInto(action)
        }
    }

    @Test
    fun portMatchesTheRecordingWithinTolerance() {
        val policy = RecordedPolicy(Fixtures.goldenJson)
        val result = GoldenReplay.run(Fixtures.goldenJson, Fixtures.config, Fixtures.motion, policy)
        println("worst ${result.worst} limits ${result.limits}")
        assertEquals(320, result.steps)
        assertTrue("worst ${result.worst} limits ${result.limits}", result.ok)
        assertEquals("The policy runs on commanded steps only", 280, policy.calls)
    }

    @Test
    fun noCommandHoldsTheStandPoseWithoutThePolicy() {
        val policy = Policy { _, _ -> throw AssertionError("The policy ran with no command") }
        val c = Controller(Fixtures.config, Fixtures.motion, policy)
        val zero = DoubleArray(3)
        repeat(100) {
            val out = c.tick(doubleArrayOf(0.0, 0.0, -1.0), zero, doubleArrayOf(0.0, 0.0, 1.0), zero)
            Fixtures.config.joints.forEachIndexed { i, j ->
                assertEquals(pulseUs(j, j.standRad), out.pulsesUs[i], 1e-9)
            }
        }
        assertEquals("The gait clock keeps running", 2.0 % 1.0, c.phase, 1e-6)
    }

    @Test
    fun pulseFromTheBriefsExample() {
        val hip = Fixtures.config.joints[0]
        assertEquals(1500.0, pulseUs(hip, 0.0), 1e-9)
        assertEquals(2500.0, pulseUs(hip, 10.0), 1e-9)
        assertEquals(6000, quarterUs(1500.0))
    }
}
