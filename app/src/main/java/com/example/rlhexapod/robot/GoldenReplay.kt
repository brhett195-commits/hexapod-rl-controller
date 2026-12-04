package com.example.rlhexapod.robot

import org.json.JSONObject

class GoldenResult(
    val ok: Boolean,
    val steps: Int,
    val worst: Map<String, Double>,
    val limits: Map<String, Double>,
)

/**
 * Replays golden_test.json through the Kotlin controller, as verify_golden.py does for the Python one:
 * reset() once, then every step's sensors and command in order, with no real sensors involved.
 * Use the config as exported, not the phone's saved calibration: the recording was made with it.
 */
object GoldenReplay {
    private val CHECKED = listOf("obs", "action", "target_rad", "pulses_us")

    fun run(goldenJson: String, cfg: RobotConfig, motion: Motion, policy: Policy): GoldenResult {
        val root = JSONObject(goldenJson)
        val tolerance = root.getJSONObject("tolerance")
        val limits = CHECKED.associateWith { tolerance.getDouble(it) }
        val steps = root.getJSONArray("steps")

        val controller = Controller(cfg, motion, policy)
        controller.reset()

        val worst = CHECKED.associateWithTo(LinkedHashMap()) { 0.0 }
        for (s in 0 until steps.length()) {
            val step = steps.getJSONObject(s)
            val out = controller.tick(
                step.getJSONArray("gravity_b").toDoubles(),
                step.getJSONArray("gyro").toDoubles(),
                step.getJSONArray("acc").toDoubles(),
                step.getJSONArray("command").toDoubles(),
            )
            val obs = DoubleArray(out.obs.size) { out.obs[it].toDouble() }
            worst.merge("obs", worstDifference(obs, step.getJSONArray("obs").toDoubles()), ::maxOf)
            worst.merge("action", worstDifference(out.action, step.getJSONArray("action").toDoubles()), ::maxOf)
            worst.merge("target_rad", worstDifference(out.targetRad, step.getJSONArray("target_rad").toDoubles()), ::maxOf)
            worst.merge("pulses_us", worstDifference(out.pulsesUs, step.getJSONArray("pulses_us").toDoubles()), ::maxOf)
        }
        return GoldenResult(CHECKED.all { worst.getValue(it) <= limits.getValue(it) }, steps.length(), worst, limits)
    }
}
