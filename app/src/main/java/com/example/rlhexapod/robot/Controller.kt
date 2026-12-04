package com.example.rlhexapod.robot

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin

/** The policy network: raw observations in, raw actions out. The normalizer is inside the model. */
fun interface Policy {
    fun run(obs: FloatArray, action: FloatArray)
}

/** Joint angle (rad) to the servo's pulse width (µs). */
fun pulseUs(joint: Joint, angle: Double): Double {
    val half = joint.travelDeg * (PI / 180.0) / 2
    val s = joint.direction * (angle - joint.centerRad) + joint.trimRad
    val mid = (joint.pulseMinUs + joint.pulseMaxUs) / 2
    val raw = mid + s / half * (joint.pulseMaxUs - joint.pulseMinUs) / 2
    return min(max(raw, joint.pulseMinUs), joint.pulseMaxUs)
}

/** Pulse width (µs) to the Maestro's quarter-microsecond target. */
fun quarterUs(pulse: Double): Int = (pulse * 4).roundToInt()

/**
 * Line-by-line port of reference_controller.py, which is the spec: the policy only works with exactly
 * these inputs in exactly this order. Everything is computed in Double, as numpy does, and only the
 * finished observation becomes Float. One instance is used from one thread; nothing here allocates
 * per tick.
 */
class Controller(private val cfg: RobotConfig, private val motion: Motion, private val policy: Policy) {

    class Output(jointCount: Int, obsSize: Int) {
        val obs = FloatArray(obsSize)
        val action = DoubleArray(jointCount)
        val targetRad = DoubleArray(jointCount)
        val pulsesUs = DoubleArray(jointCount)
    }

    /** Direction, trim and travel can change after calibration. The rest of a joint can't. */
    var joints: List<Joint> = cfg.joints

    private val n = cfg.joints.size
    private val stand = DoubleArray(n) { cfg.joints[it].standRad }
    private val lo = DoubleArray(n) { cfg.joints[it].minRad }
    private val hi = DoubleArray(n) { cfg.joints[it].maxRad }
    private val maxSpeed = DoubleArray(n) { cfg.joints[it].maxSpeedRadS }
    private val dt = 1.0 / cfg.controlHz

    private val tables = BLEND_ORDER.map { motion.directions[it] }
    private val speeds = DoubleArray(BLEND_ORDER.size) { motion.blendSpeeds[BLEND_ORDER[it]] ?: 0.0 }

    val out = Output(n, cfg.obsSize)
    var phase = 0.0
        private set

    private val action = DoubleArray(n)
    private val sent = DoubleArray(n)
    private val sentBefore = DoubleArray(n)

    // Past IMU readings as a ring, newest at historyHead. Empty until the first reading fills it.
    private val history = Array(cfg.historyKeep) { DoubleArray(IMU_SIZE) }
    private var historyHead = 0
    private var historyFilled = false

    private val imu = DoubleArray(IMU_SIZE)
    private val origin = DoubleArray(n)
    private val weights = DoubleArray(BLEND_ORDER.size)
    private val rawAction = FloatArray(n)

    init {
        val expected = IMU_SIZE + n + n + n + 3 + 3 + 2 + cfg.historyFrames * IMU_SIZE
        require(expected == cfg.obsSize) { "Observation layout adds up to $expected, config says ${cfg.obsSize}" }
        require(n == cfg.actionSize) { "${cfg.actionSize} actions for $n joints" }
        reset()
    }

    fun reset() {
        phase = 0.0
        action.fill(0.0)
        stand.copyInto(sent)
        stand.copyInto(sentBefore)
        historyFilled = false
        historyHead = 0
    }

    /** How much of each direction a command asks for; together at most 1. */
    private fun blendWeights(command: DoubleArray) {
        var total = 0.0
        for (d in BLEND_ORDER.indices) {
            val raw = when (d) {
                FORWARD -> command[0]
                BACKWARD -> -command[0]
                LEFT -> command[1]
                RIGHT -> -command[1]
                TURN_LEFT -> command[2]
                else -> -command[2]
            }
            weights[d] = if (tables[d] != null) min(max(raw / speeds[d], 0.0), 1.0) else 0.0
            total += weights[d]
        }
        if (total > 1.0) {
            for (d in weights.indices) weights[d] /= total
        }
    }

    /** The walking motion's pose for this command: the base pose plus each direction's difference, by its weight. */
    private fun motionPose(phase: Double, command: DoubleArray, q: DoubleArray) {
        blendWeights(command)
        motion.baseRad.copyInto(q)
        for (d in weights.indices) {
            val w = weights[d]
            if (w > 0) {
                // A direction's pose at a phase in [0, 1): linear between the table's rows, wrapping round.
                val table = tables[d]!!
                val rows = table.size
                val x = (phase % 1.0) * rows
                val i = floor(x).toInt() % rows
                val f = x - floor(x)
                val a = table[i]
                val b = table[(i + 1) % rows]
                for (k in 0 until n) {
                    q[k] += w * ((a[k] * (1 - f) + b[k] * f) - motion.baseRad[k])
                }
            }
        }
    }

    /** The policy's input, in this exact order. */
    private fun observe(gravityB: DoubleArray, gyro: DoubleArray, acc: DoubleArray, command: DoubleArray) {
        gravityB.copyInto(imu, 0, 0, 3)
        gyro.copyInto(imu, 3, 0, 3)
        acc.copyInto(imu, 6, 0, 3)

        val obs = out.obs
        var o = 0
        for (v in imu) obs[o++] = v.toFloat()
        for (i in 0 until n) obs[o++] = (sent[i] - stand[i]).toFloat() // no joint feedback: the angles commanded, not measured
        for (i in 0 until n) {
            val rate = min(max((sent[i] - sentBefore[i]) / dt, -maxSpeed[i]), maxSpeed[i])
            obs[o++] = (rate * 0.1).toFloat()
        }
        for (i in 0 until n) obs[o++] = action[i].toFloat()
        for (i in 0 until 3) obs[o++] = command[i].toFloat()
        for (i in 0 until 3) obs[o++] = 0f // a goal: unused for W A S D
        obs[o++] = sin(2 * PI * phase).toFloat()
        obs[o++] = cos(2 * PI * phase).toFloat()
        for (k in 0 until cfg.historyFrames) { // 3, 6, 9… steps ago, newest first
            val frame = if (historyFilled) history[(historyHead + cfg.historyEvery - 1 + k * cfg.historyEvery) % cfg.historyKeep] else imu
            for (v in frame) obs[o++] = v.toFloat()
        }
    }

    private fun pushHistory() {
        if (!historyFilled) {
            for (frame in history) imu.copyInto(frame)
            historyFilled = true
        }
        historyHead = (historyHead + cfg.historyKeep - 1) % cfg.historyKeep
        imu.copyInto(history[historyHead])
    }

    /** One control step. With no command the robot holds its pose and the policy's output isn't used. */
    fun tick(gravityB: DoubleArray, gyro: DoubleArray, acc: DoubleArray, command: DoubleArray): Output {
        observe(gravityB, gyro, acc, command)
        motionPose(phase, command, origin)
        if (command.all { it == 0.0 } && cfg.holdStillWithNoCommand) {
            out.action.fill(0.0)
            for (i in 0 until n) out.targetRad[i] = clip(origin[i], lo[i], hi[i])
        } else {
            policy.run(out.obs, rawAction)
            for (i in 0 until n) {
                out.action[i] = rawAction[i].toDouble()
                out.targetRad[i] = clip(origin[i] + cfg.actionScale * clip(out.action[i], -5.0, 5.0), lo[i], hi[i])
            }
        }
        sent.copyInto(sentBefore)
        out.targetRad.copyInto(sent)
        out.action.copyInto(action)
        phase = (phase + motion.cyclesPerS * dt) % 1.0
        pushHistory()
        val joints = joints
        for (i in 0 until n) out.pulsesUs[i] = pulseUs(joints[i], out.targetRad[i])
        return out
    }

    private fun clip(v: Double, low: Double, high: Double) = min(max(v, low), high)

    private companion object {
        const val IMU_SIZE = 9
        val BLEND_ORDER = listOf("forward", "backward", "left", "right", "turn_left", "turn_right")
        const val FORWARD = 0
        const val BACKWARD = 1
        const val LEFT = 2
        const val RIGHT = 3
        const val TURN_LEFT = 4
    }
}

/** The largest difference between two arrays, for the golden test. */
internal fun worstDifference(actual: DoubleArray, expected: DoubleArray): Double {
    require(actual.size == expected.size) { "${actual.size} values, expected ${expected.size}" }
    var worst = 0.0
    for (i in actual.indices) worst = max(worst, abs(actual[i] - expected[i]))
    return worst
}
