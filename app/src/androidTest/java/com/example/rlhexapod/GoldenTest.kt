package com.example.rlhexapod

import android.util.Log
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.rlhexapod.robot.GoldenReplay
import com.example.rlhexapod.robot.Motion
import com.example.rlhexapod.robot.OnnxPolicy
import com.example.rlhexapod.robot.RobotConfig
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The port against the simulator's recording, through the real model. It must pass before anything is
 * sent to a servo. A mismatch means the port is wrong: fix the port, never the tolerance.
 * Run it on the phone itself: ./gradlew connectedDebugAndroidTest
 */
@RunWith(AndroidJUnit4::class)
class GoldenTest {
    private val assets = InstrumentationRegistry.getInstrumentation().targetContext.assets
    private fun text(name: String) = assets.open(name).bufferedReader().use { it.readText() }

    @Test
    fun portReproducesTheRecording() {
        val cfg = RobotConfig.parse(text("robot_config.json"))
        val motion = Motion.parse(text("motion.json"))
        val model = assets.open("policy.onnx").use { it.readBytes() }
        val result = OnnxPolicy(model, cfg.obsSize).use { policy ->
            GoldenReplay.run(text("golden_test.json"), cfg, motion, policy)
        }
        Log.i("GoldenTest", "ok=${result.ok} steps=${result.steps} worst=${result.worst} limits=${result.limits}")
        assertEquals(320, result.steps)
        assertTrue("worst ${result.worst}, limits ${result.limits}", result.ok)
    }

    /** Only reports, because an emulator's timing says little: read this line when it runs on the phone. */
    @Test
    fun reportInferenceTime() {
        val cfg = RobotConfig.parse(text("robot_config.json"))
        val model = assets.open("policy.onnx").use { it.readBytes() }
        OnnxPolicy(model, cfg.obsSize).use { policy ->
            val obs = FloatArray(cfg.obsSize)
            val action = FloatArray(cfg.actionSize)
            repeat(100) { policy.run(obs, action) } // warm up
            val times = LongArray(1000) {
                val start = System.nanoTime()
                policy.run(obs, action)
                System.nanoTime() - start
            }
            times.sort()
            Log.i("GoldenTest", "inference ms: median ${times[500] / 1e6}, 99% ${times[990] / 1e6}, worst ${times[999] / 1e6}")
        }
    }
}
