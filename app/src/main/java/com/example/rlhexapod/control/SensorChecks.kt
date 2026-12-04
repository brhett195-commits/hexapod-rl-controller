package com.example.rlhexapod.control

import com.example.rlhexapod.imu.ImuSample
import kotlin.math.abs

data class SensorCheckState(
    val flat: Boolean = false,
    val noseDown: Boolean = false,
    val leftDown: Boolean = false,
    val turnLeft: Boolean = false,
) {
    val passed get() = flat && noseDown && leftDown && turnLeft
}

/** The live checks on the Sensors screen. A pass needs the reading held for a moment, then stays. */
class SensorChecks(var state: SensorCheckState = SensorCheckState()) {
    private var flatTicks = 0
    private var noseTicks = 0
    private var leftTicks = 0
    private var turnTicks = 0

    fun reset() {
        state = SensorCheckState()
        flatTicks = 0
        noseTicks = 0
        leftTicks = 0
        turnTicks = 0
    }

    /** True when something newly passed. */
    fun update(s: ImuSample): Boolean {
        val g = s.gravityB
        val w = s.gyro
        flatTicks = if (g[2] < -0.95 && abs(g[0]) < 0.2 && abs(g[1]) < 0.2) flatTicks + 1 else 0
        noseTicks = if (g[0] > 0.4 && abs(g[1]) < g[0]) noseTicks + 1 else 0
        leftTicks = if (g[1] > 0.4 && abs(g[0]) < g[1]) leftTicks + 1 else 0
        turnTicks = if (w[2] > 0.5 && abs(w[0]) < w[2] && abs(w[1]) < w[2]) turnTicks + 1 else 0
        val next = SensorCheckState(
            flat = state.flat || flatTicks >= HOLD_TICKS,
            noseDown = state.noseDown || noseTicks >= HOLD_TICKS,
            leftDown = state.leftDown || leftTicks >= HOLD_TICKS,
            turnLeft = state.turnLeft || turnTicks >= TURN_TICKS,
        )
        val changed = next != state
        state = next
        return changed
    }

    private companion object {
        const val HOLD_TICKS = 25 // 0.5 s at 50 Hz
        const val TURN_TICKS = 5
    }
}
