package com.example.rlhexapod.control

import com.example.rlhexapod.imu.ImuSample
import com.example.rlhexapod.imu.ImuSource
import com.example.rlhexapod.imu.Mount
import com.example.rlhexapod.imu.SensorsInfo
import com.example.rlhexapod.robot.Controller
import com.example.rlhexapod.robot.GoldenResult
import com.example.rlhexapod.robot.Joint
import com.example.rlhexapod.robot.Motion
import com.example.rlhexapod.robot.Policy
import com.example.rlhexapod.robot.RobotConfig
import com.example.rlhexapod.robot.pulseUs
import com.example.rlhexapod.robot.quarterUs
import com.example.rlhexapod.servo.ServoLink
import java.io.IOException
import java.util.concurrent.ConcurrentLinkedQueue
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt

enum class Mode {
    DRY_RUN, JOG, CENTER_RAMP, CENTER, STAND_PLACE, STAND_RAMP, STAND, WALK, STOP_HOLD, LIMP;

    /** Any servo might be getting pulses. */
    val powered get() = this != DRY_RUN && this != LIMP
}

sealed interface UiCommand {
    data class Stop(val why: String) : UiCommand
    data object DryRun : UiCommand
    data object JogStart : UiCommand
    data class JogSelect(val joint: Int) : UiCommand
    data class JogStep(val deg: Double) : UiCommand
    data object JogCenter : UiCommand
    data object JogReverse : UiCommand
    data class JogTrim(val deltaDeg: Double) : UiCommand
    data class JogTravel(val deg: Double, val allJoints: Boolean) : UiCommand
    data object JogSetCenter : UiCommand
    data object JogStandPose : UiCommand
    data class MirrorSide(val left: Boolean) : UiCommand
    data class CenterAtStand(val value: Boolean) : UiCommand
    data class PinsStartAtOne(val value: Boolean) : UiCommand
    data class JogConfirm(val ok: Boolean) : UiCommand
    data class SetupConfirmed(val ok: Boolean) : UiCommand
    data object CenterAll : UiCommand
    data object Stand : UiCommand
    data object StandContinue : UiCommand
    data object Walk : UiCommand
    data class SetMount(val front: Int, val left: Int) : UiCommand
    data object RecalibrateGyro : UiCommand
    data object ResetSensorChecks : UiCommand
    data class LimpTested(val passed: Boolean) : UiCommand
}

class LoopStats {
    var hz = 0.0
        private set
    var worstMs = 0.0
        private set
    var slowTicks = 0L
        private set
    var missedTicks = 0L
        private set

    private var windowStart = 0L
    private var windowTicks = 0
    private var windowWorst = 0L
    private var previousWorst = 0L

    fun record(startNs: Long, endNs: Long, missed: Long) {
        val took = endNs - startNs
        if (took > SLOW_NS) slowTicks++
        missedTicks += missed
        windowWorst = max(windowWorst, took)
        windowTicks++
        if (windowStart == 0L) windowStart = startNs
        val elapsed = startNs - windowStart
        if (elapsed >= WINDOW_NS) {
            hz = (windowTicks - 1) * 1e9 / elapsed
            worstMs = max(windowWorst, previousWorst) / 1e6
            previousWorst = windowWorst
            windowWorst = 0
            windowTicks = 1
            windowStart = startNs
        }
    }

    fun resetCounts() {
        slowTicks = 0
        missedTicks = 0
    }

    private companion object {
        const val SLOW_NS = 10_000_000L
        const val WINDOW_NS = 1_000_000_000L
    }
}

/**
 * Everything the robot does, one tick at a time, on the control thread. What the page asks for arrives
 * through [post] and is applied between ticks, so USB and all this state are single-threaded.
 *
 * Every mode comes down to [held], the target per joint, sent on every tick so the Maestro's Timeout
 * only fires when the app has really gone. Target 0 means no pulses: that servo is limp.
 */
class Supervisor(
    private val cfg: RobotConfig,
    motion: Motion,
    policy: Policy,
    private val link: ServoLink,
    private val imu: ImuSource,
    private val store: CalibrationStore,
    savedCalibration: String? = null,
) {
    val keys = KeyState(cfg)
    val stats = LoopStats()

    @Volatile var status: Status? = null
        private set

    private val policyText = listOf(cfg.policyName, cfg.session, cfg.policyFile).filter { it.isNotEmpty() }.joinToString(" · ")
    private val n = cfg.joints.size
    private val dt = 1.0 / cfg.controlHz
    private val tiltLimit = -cos(cfg.tiltStopDeg * DEG)
    private val calibration = Calibration(cfg.joints, cfg.pinsStartAtOne).apply { load(savedCalibration) }
    private var joints: List<Joint> = calibration.joints()
    private val controller = Controller(cfg, motion, policy).also { it.joints = joints }
    private val checks = SensorChecks(calibration.checks)
    private val commands = ConcurrentLinkedQueue<UiCommand>()

    @Volatile private var golden: GoldenResult? = null
    @Volatile private var goldenError = ""

    private var mode = Mode.DRY_RUN
    private var reason = ""
    private var note = ""
    private var noteUntilNs = 0L
    private var nowNs = 0L
    private var lastError = ""
    private var tickCount = 0L

    private val sample = ImuSample()
    private val command = DoubleArray(3)
    private var activeKeys = ""
    private val pulses = DoubleArray(n)
    private val held = IntArray(n)
    private val nextHeld = IntArray(n)
    private var byChannel = IntArray(0)
    private var maestroErrors = 0

    private var holdUntilNs = 0L

    private var jogJoint = 0
    private var jogOffsetRad = 0.0
    private var jogPositionQ = -1
    private var jogClamped = false

    private val poseTarget = IntArray(n)
    private val ramp = DoubleArray(n)
    private val rampStep = DoubleArray(n)
    private val startQueue = ArrayDeque<Int>()
    private var unstartedLabels = emptyList<String>()
    private var nextStartNs = 0L
    private var standSinceNs = 0L
    private var standChecked = false
    private var standClamps = emptyList<String>()
    private var nextReadbackNs = 0L
    private var poseGoal = PoseGoal.STAND

    // What the Maestro has been told its speed and acceleration limits are; -1 is "it hasn't been told".
    private var appliedSpeed = -1
    private var appliedAccel = -1

    /** 90°/s, in the Maestro's quarter-µs per 10 ms. Derived from this robot's travel and pulse range. */
    private val slowSpeedQ = run {
        val j = cfg.joints[0]
        val quartersPerDeg = (j.pulseMaxUs - j.pulseMinUs) * 4 / j.travelDeg
        max(1.0, LIMIT_DEG_S * quartersPerDeg / 100.0).roundToInt()
    }
    private val slowAccelQ = max(1, slowSpeedQ / LIMIT_RAMP_STEPS)

    private var sensorsInfo: SensorsInfo = imu.info()

    init {
        imu.mount = calibration.mount
    }

    fun post(command: UiCommand) {
        commands.add(command)
    }

    fun setGolden(result: GoldenResult) {
        golden = result
    }

    fun setGoldenError(message: String) {
        goldenError = message
    }

    fun tick(nowNs: Long) {
        this.nowNs = nowNs
        tickCount++
        if (note.isNotEmpty() && nowNs > noteUntilNs) note = ""
        try {
            imu.read(sample, nowNs)
            if (tickCount % SENSOR_INFO_TICKS == 1L) sensorsInfo = imu.info()
            drainCommands(nowNs)
            activeKeys = keys.activeKeys(nowNs)
            keys.command(activeKeys, command)
            safetyChecks(nowNs)
            runMode(nowNs)
        } catch (t: Throwable) {
            lastError = t.toString()
            stop("Exception in the control loop: $t", nowNs)
        }
        // Outside the try: the end of a hold can't depend on anything above having worked.
        if (mode == Mode.STOP_HOLD && nowNs >= holdUntilNs) limp("$reason. The 10 s hold ended, so the servos were let go.")
        send()
        if (tickCount % PUBLISH_TICKS == 0L) status = buildStatus(nowNs)
    }

    /** The service is going away: no pulses on any channel. */
    fun shutdown() {
        limp("The app stopped")
        send()
    }

    private fun drainCommands(nowNs: Long) {
        while (true) {
            val c = commands.poll() ?: return
            apply(c, nowNs)
        }
    }

    private fun apply(c: UiCommand, nowNs: Long) {
        note = ""
        when (c) {
            is UiCommand.Stop -> stop(c.why, nowNs)
            UiCommand.DryRun -> when (mode) {
                Mode.DRY_RUN -> Unit
                Mode.JOG, Mode.LIMP, Mode.CENTER -> enterDryRun()
                else -> refuse(stopFirst())
            }
            UiCommand.JogStart -> jogStart()
            is UiCommand.JogSelect -> ifJogging {
                if (c.joint in 0 until n) {
                    jogJoint = c.joint
                    jogOffsetRad = 0.0
                    jogClamped = false
                    jogPositionQ = -1
                }
            }
            is UiCommand.JogStep -> ifJogging { jogStep(c.deg) }
            UiCommand.JogCenter -> ifJogging { jogOffsetRad = 0.0 }
            UiCommand.JogReverse -> ifJogging {
                calibration.direction[jogJoint] = -calibration.direction[jogJoint]
                // Back to center first: flipping at an offset would swing the servo across twice the offset.
                jogOffsetRad = 0.0
                calibrationChanged(jogJoint)
            }
            is UiCommand.JogTrim -> ifJogging {
                val trim = calibration.trimRad[jogJoint] + c.deltaDeg * DEG
                calibration.trimRad[jogJoint] = trim.coerceIn(-MAX_TRIM_DEG * DEG, MAX_TRIM_DEG * DEG)
                calibrationChanged(jogJoint)
            }
            is UiCommand.JogTravel -> ifJogging {
                if (c.deg in MIN_TRAVEL_DEG..MAX_TRAVEL_DEG) {
                    jogOffsetRad = 0.0
                    if (c.allJoints) {
                        calibration.travelDeg.fill(c.deg)
                        calibrationChanged(null)
                    } else {
                        calibration.travelDeg[jogJoint] = c.deg
                        calibrationChanged(jogJoint)
                    }
                }
            }
            // Where the joint is now becomes its center: the offset you dialed in folds into the trim.
            UiCommand.JogSetCenter -> ifJogging {
                val j = joints[jogJoint]
                val wanted = calibration.trimRad[jogJoint] + j.direction * jogOffsetRad
                val limit = MAX_TRIM_DEG * DEG
                calibration.trimRad[jogJoint] = wanted.coerceIn(-limit, limit)
                jogOffsetRad = 0.0
                calibrationChanged(jogJoint)
                if (abs(wanted) > limit) {
                    setNote("That is more than ±${MAX_TRIM_DEG.roundToInt()}° from the servo's middle, so the trim stopped there. Move the horn a tooth or two and set the center again.")
                } else {
                    setNote("${j.label}: this is now its center, ${pulseUs(joints[jogJoint], joints[jogJoint].centerRad).roundToInt()} µs.")
                }
            }
            // Where this one joint has to be for the robot to stand. One joint at a time, feet off the ground.
            UiCommand.JogStandPose -> ifJogging {
                val j = joints[jogJoint]
                jogOffsetRad = (j.standRad - j.centerRad).coerceIn(j.minRad - j.centerRad, j.maxRad - j.centerRad)
                jogClamped = false
                jogPositionQ = -1
            }
            // A hexapod's two sides are mirror images, so one side's servos have to turn the other way.
            is UiCommand.MirrorSide -> if (mode == Mode.DRY_RUN || mode == Mode.JOG || mode == Mode.LIMP || mode == Mode.CENTER) {
                val side = if (c.left) 'L' else 'R'
                val flipped = (0 until n).filter { sideOf(it) == side }
                for (i in flipped) calibration.direction[i] = -calibration.direction[i]
                jogOffsetRad = 0.0
                calibrationChanged(null)
                setNote("Flipped ${flipped.size} servos on the ${if (c.left) "left" else "right"} side.")
            } else {
                refuse(stopFirst())
            }
            // What the servo's middle means. It moves every servo, so not while the robot is holding itself up.
            is UiCommand.CenterAtStand -> if (mode == Mode.DRY_RUN || mode == Mode.JOG || mode == Mode.LIMP) {
                calibration.centerAtStand = c.value
                jogOffsetRad = 0.0
                calibrationChanged(null)
                setNote(
                    if (c.value) "The servo middle is now the simulator's standing pose."
                    else "The servo middle is now the exported center, the model's zero pose."
                )
            } else {
                refuse("Change this in Dry run or Jog, with the feet off the ground")
            }
            is UiCommand.PinsStartAtOne -> if (mode == Mode.DRY_RUN || mode == Mode.JOG || mode == Mode.LIMP || mode == Mode.CENTER) {
                calibration.pinsStartAtOne = c.value
                // The channel map changed, so nothing that was checked was checked on this map.
                calibration.setupConfirmed = false
                jogOffsetRad = 0.0
                calibrationChanged(null)
            } else {
                refuse(stopFirst())
            }
            is UiCommand.JogConfirm -> ifJogging {
                calibration.confirmed[jogJoint] = c.ok
                save()
            }
            is UiCommand.SetupConfirmed -> {
                calibration.setupConfirmed = c.ok
                save()
            }
            UiCommand.CenterAll -> beginPose(PoseGoal.CENTER, nowNs)
            UiCommand.Stand -> beginPose(PoseGoal.STAND, nowNs)
            UiCommand.StandContinue -> if (mode == Mode.STAND_PLACE) {
                mode = Mode.STAND_RAMP
                nextStartNs = nowNs
            }
            UiCommand.Walk -> beginWalk()
            is UiCommand.SetMount -> if (mode == Mode.DRY_RUN || mode == Mode.LIMP) {
                val m = Mount(c.front, c.left)
                if (m.valid) {
                    calibration.mount = m
                    imu.mount = m
                    checks.reset()
                    calibration.checks = checks.state
                    save()
                } else {
                    refuse("Those two can't be the same phone axis")
                }
            } else {
                refuse("Change the mount only in Dry run or when limp")
            }
            UiCommand.RecalibrateGyro -> if (mode == Mode.DRY_RUN || mode == Mode.LIMP || mode == Mode.JOG || mode == Mode.CENTER) {
                imu.recalibrateGyro()
            } else {
                refuse(stopFirst())
            }
            UiCommand.ResetSensorChecks -> {
                checks.reset()
                calibration.checks = checks.state
                save()
            }
            is UiCommand.LimpTested -> {
                calibration.limpTested = c.passed
                save()
            }
        }
    }

    private inline fun ifJogging(action: () -> Unit) {
        if (mode == Mode.JOG) action() else refuse("Start the jog first")
    }

    private fun refuse(why: String) {
        setNote(why)
    }

    private fun stopFirst() = if (mode == Mode.STOP_HOLD) "Wait for the 10 s hold to end" else "Press STOP first"

    private fun setNote(text: String) {
        note = text
        noteUntilNs = nowNs + NOTE_NS
    }

    private fun calibrationChanged(joint: Int?) {
        if (joint == null) calibration.confirmed.fill(false) else calibration.confirmed[joint] = false
        joints = calibration.joints()
        controller.joints = joints
        jogClamped = false
        jogPositionQ = -1
        save()
    }

    private fun save() {
        store.save(calibration.toJson())
    }

    // ---- what stops the robot ----

    private fun safetyChecks(nowNs: Long) {
        if (mode.powered && !link.connected) {
            limp("The USB connection to the Maestro was lost")
            return
        }
        // A fallen robot holding a pose burns out its servos, so this one doesn't wait out the hold.
        if (mode in TILT_GUARDED && sample.gravityB[2] > tiltLimit) {
            limp("Tilted over ${cfg.tiltStopDeg.roundToInt()}°")
            return
        }
        if (mode.powered && mode != Mode.STOP_HOLD) {
            if (nowNs - keys.lastHeardNs > CONNECTION_LOST_NS) {
                stop("Lost the connection to the page", nowNs)
            } else if (mode in SENSOR_GUARDED && sample.ageNs > SENSOR_STALE_NS) {
                stop("The phone's sensors stopped updating", nowNs)
            }
        }
    }

    /** Hold the last pose for 10 s, then let go. */
    private fun stop(why: String, nowNs: Long) {
        when (mode) {
            Mode.DRY_RUN, Mode.LIMP -> {
                // No servo is on. Just make sure nothing stays commanded.
                keys.clear(nowNs)
                setNote(why)
            }
            Mode.STOP_HOLD -> Unit // already stopping: pressing STOP again mustn't extend the hold
            else -> {
                mode = Mode.STOP_HOLD
                reason = why
                holdUntilNs = nowNs + STOP_HOLD_NS
                keys.clear(nowNs)
            }
        }
    }

    private fun limp(why: String) {
        mode = Mode.LIMP
        reason = why
        held.fill(0)
    }

    private fun enterDryRun() {
        mode = Mode.DRY_RUN
        reason = ""
        held.fill(0)
        standClamps = emptyList()
        controller.reset()
    }

    // ---- what each mode sends ----

    private fun runMode(nowNs: Long) {
        when (mode) {
            Mode.DRY_RUN -> {
                runController()
                updateSensorChecks()
                held.fill(0)
            }
            Mode.WALK -> {
                runController()
                // Into held only once all of it worked: if this throws, the hold keeps the last good pose.
                for (i in 0 until n) nextHeld[i] = quarterUs(pulses[i])
                nextHeld.copyInto(held)
            }
            Mode.JOG -> runJog()
            Mode.STAND_PLACE -> Unit
            Mode.STAND_RAMP, Mode.CENTER_RAMP -> runRamp(nowNs)
            Mode.STAND, Mode.CENTER -> checkStandReadback(nowNs)
            Mode.STOP_HOLD -> Unit
            Mode.LIMP -> {
                updateSensorChecks()
                held.fill(0)
            }
        }
    }

    private fun runController() {
        val out = controller.tick(sample.gravityB, sample.gyro, sample.acc, command)
        out.pulsesUs.copyInto(pulses)
    }

    private fun updateSensorChecks() {
        if (sample.ageNs < SENSOR_STALE_NS && checks.update(sample)) {
            calibration.checks = checks.state
            save()
        }
    }

    private fun send() {
        if (!link.connected) {
            // A board that comes back has forgotten nothing, but this app no longer knows what it was told.
            appliedSpeed = -1
            appliedAccel = -1
            return
        }
        val count = link.channelCount
        if (byChannel.size != count) byChannel = IntArray(count)
        byChannel.fill(0)
        // The golden test must pass before anything is sent to a servo.
        if (golden?.ok == true) {
            for (j in 0 until n) {
                val ch = channelOf(j)
                if (ch in 0 until count) byChannel[ch] = held[j]
            }
        }
        try {
            applyLimits()
            link.write(byChannel)
        } catch (e: Exception) {
            appliedSpeed = -1
            appliedAccel = -1
            link.fail(e.message ?: e.toString())
            if (mode.powered) limp("A USB write failed: ${e.message}")
        }
    }

    /**
     * Everything but walking gets a speed and acceleration cap, so a servo that has just been given
     * pulses slews to its first target instead of slamming to it and throwing the robot over. Walking
     * gets no cap: the policy was trained without one.
     */
    private fun applyLimits() {
        val speed = if (mode == Mode.WALK) 0 else slowSpeedQ
        val accel = if (mode == Mode.WALK) 0 else slowAccelQ
        if (speed == appliedSpeed && accel == appliedAccel) return
        link.writeLimits(speed, accel)
        appliedSpeed = speed
        appliedAccel = accel
    }

    /** 'L' or 'R' from the joint's label, which is where this robot's leg names live. */
    private fun sideOf(joint: Int) = cfg.joints[joint].label.firstOrNull()?.uppercaseChar() ?: '?'

    private fun channelOf(joint: Int) = joints[joint].printedPin - if (calibration.pinsStartAtOne) 1 else 0

    // ---- gates ----

    private fun sensorProblems(): List<String> {
        val s = sensorsInfo
        val problems = ArrayList<String>()
        if (!s.gyro.present) problems += "This phone has no TYPE_GYROSCOPE. The policy needs it."
        if (!s.gravity.present) problems += "This phone has no TYPE_GRAVITY. The policy needs it."
        if (!s.accel.present) problems += "This phone has no TYPE_ACCELEROMETER. The policy needs it."
        if (s.gyro.present && s.gyro.hz < SENSOR_HZ_FLOOR) problems += "The gyroscope runs at ${s.gyro.hz.roundToInt()} Hz, under the ${MIN_SENSOR_HZ.roundToInt()} Hz the policy needs."
        if (s.gravity.present && s.gravity.hz < SENSOR_HZ_FLOOR) problems += "The gravity sensor runs at ${s.gravity.hz.roundToInt()} Hz, under the ${MIN_SENSOR_HZ.roundToInt()} Hz the policy needs."
        return problems
    }

    private fun servoBlockers(): List<String> {
        val blockers = ArrayList<String>()
        val g = golden
        when {
            g?.ok == true -> Unit
            g != null -> blockers += "The golden test failed: the Kotlin port is wrong. Nothing may be sent to a servo."
            goldenError.isNotEmpty() -> blockers += "The golden test couldn't run: $goldenError"
            else -> blockers += "The golden test is still running"
        }
        if (!link.connected) {
            blockers += "The Maestro isn't connected (${link.status})"
        } else {
            val outside = (0 until n).filter { channelOf(it) !in 0 until link.channelCount }
            if (outside.isNotEmpty()) {
                blockers += "With this pin setting, ${outside.joinToString { joints[it].label }} would be on a channel this board doesn't have"
            }
        }
        return blockers
    }

    /**
     * Only what is wrong right now stops a move. A gate that asks the user to perform something and tick
     * it — the Sensors screen's live checks, the per-joint confirmations, the force-stop test — is a
     * first-build check, not evidence about this run, so it reports itself on its own screen and lets the
     * robot move. What stays is what a tick can't stand in for: the golden test, the board, sensors the
     * policy can't run without, the loop rate, and the Maestro's own readback of the pose.
     */
    private fun jogBlockers(): List<String> {
        val blockers = ArrayList(servoBlockers())
        blockers += sensorProblems()
        return blockers
    }

    /** Holding every servo at its center moves servos, so it needs the board, but none of the setup it is for. */
    private fun centerBlockers(): List<String> = servoBlockers()

    private fun standBlockers(): List<String> = jogBlockers()

    private fun walkBlockers(): List<String> {
        val blockers = ArrayList(standBlockers())
        if (mode != Mode.STAND) blockers += "Get to Stand first"
        if (mode == Mode.STAND && !standChecked) blockers += "Still waiting for the legs to reach the stand pose"
        if (standClamps.isNotEmpty()) blockers += "The Maestro isn't reaching the stand pose: ${standClamps.joinToString("; ")}. Set each channel's Min and Max in Maestro Control Center."
        if (!sensorsInfo.biasReady) blockers += "The gyro bias isn't measured yet: keep the phone still for 2 s"
        if (stats.hz < cfg.controlHz * MIN_LOOP_RATE) {
            blockers += "The control loop is at %.0f Hz, and the policy was trained at %.0f Hz. Close other apps and let the phone cool.".format(stats.hz, cfg.controlHz)
        }
        return blockers
    }

    // ---- jog ----

    private fun jogStart() {
        if (mode != Mode.DRY_RUN && mode != Mode.LIMP && mode != Mode.JOG && mode != Mode.CENTER) {
            refuse(stopFirst())
            return
        }
        val blockers = jogBlockers()
        if (blockers.isNotEmpty()) {
            refuse("Jog is blocked: ${blockers.first()}")
            return
        }
        maestroErrors = link.readErrors()
        mode = Mode.JOG
        reason = ""
        // Whatever the last pose didn't reach, this is where it gets fixed; the readout starts clean.
        standClamps = emptyList()
        jogOffsetRad = 0.0
        jogPositionQ = -1
        jogClamped = false
    }

    private fun jogStep(deg: Double) {
        // Clip here too, or steps past a limit would have to be undone one by one.
        jogOffsetRad = (jogOffsetRad + deg * DEG).coerceIn(jogOffsetRange(joints[jogJoint]))
        jogClamped = false
        jogPositionQ = -1
    }

    /**
     * How far the jog may move this joint from its center: the joint's own limits, and no further than
     * the servo's travel can express. With the middle at the standing pose those two aren't symmetric,
     * and an offset the pulse range can't reach would read as a number the leg never goes to.
     */
    private fun jogOffsetRange(j: Joint): ClosedFloatingPointRange<Double> {
        val half = j.travelDeg * DEG / 2
        // s = direction * offset + trim has to stay inside ±half.
        val a = (-half - j.trimRad) / j.direction
        val b = (half - j.trimRad) / j.direction
        val low = max(j.minRad - j.centerRad, min(a, b))
        val high = min(j.maxRad - j.centerRad, max(a, b))
        return if (low <= high) low..high else 0.0..0.0
    }

    /** One joint at a time, starting at the pulse for center_rad, which doesn't depend on the direction. */
    private fun runJog() {
        held.fill(0)
        val j = joints[jogJoint]
        val pulse = pulseUs(j, (j.centerRad + jogOffsetRad).coerceIn(j.minRad, j.maxRad))
        held[jogJoint] = quarterUs(pulse)
        if (tickCount % JOG_READBACK_TICKS == 0L && channelOf(jogJoint) in 0 until link.channelCount) {
            try {
                jogPositionQ = link.readTarget(channelOf(jogJoint))
                jogClamped = abs(jogPositionQ - held[jogJoint]) > READBACK_TOLERANCE_Q
            } catch (_: IOException) {
                jogPositionQ = -1
            }
        }
    }

    // ---- stand, and holding every servo at its center ----

    private enum class PoseGoal { STAND, CENTER }

    /** The angle this joint has to hold for the goal pose. */
    private fun poseAngle(goal: PoseGoal, j: Joint) =
        (if (goal == PoseGoal.STAND) j.standRad else j.centerRad).coerceIn(j.minRad, j.maxRad)

    private fun beginPose(goal: PoseGoal, nowNs: Long) {
        val name = if (goal == PoseGoal.STAND) "Stand" else "Center"
        if (mode != Mode.DRY_RUN && mode != Mode.LIMP && mode != Mode.JOG && mode != Mode.STOP_HOLD &&
            mode != Mode.CENTER && mode != Mode.STAND
        ) {
            refuse("$name can't start from here")
            return
        }
        val blockers = if (goal == PoseGoal.STAND) standBlockers() else centerBlockers()
        if (blockers.isNotEmpty()) {
            refuse("$name is blocked: ${blockers.first()}")
            return
        }
        // A servo with no pulses can't report where it is, so ask the Maestro what each channel was last told.
        val last = IntArray(n) { link.readTarget(channelOf(it)) }
        startQueue.clear()
        for (i in 0 until n) {
            val j = joints[i]
            poseTarget[i] = quarterUs(pulseUs(j, poseAngle(goal, j)))
            val quartersPerRad = (j.pulseMaxUs - j.pulseMinUs) * 4 / (j.travelDeg * DEG)
            rampStep[i] = STAND_RAMP_DEG_S * DEG * dt * quartersPerRad
            ramp[i] = last[i].toDouble()
            held[i] = last[i]
            if (last[i] == 0) startQueue.addLast(i)
        }
        poseGoal = goal
        standChecked = false
        standClamps = emptyList()
        nextReadbackNs = 0L
        unstartedLabels = startQueue.map { joints[it].label }
        reason = ""
        // Centering is the step that finds out where a leg is, so it can't ask for the legs to be put
        // there first; the Maestro's speed cap is what keeps that move slow. Standing can ask, and does.
        mode = if (goal == PoseGoal.CENTER || startQueue.isEmpty()) rampMode(goal) else Mode.STAND_PLACE
        nextStartNs = nowNs
    }

    private fun rampMode(goal: PoseGoal) = if (goal == PoseGoal.STAND) Mode.STAND_RAMP else Mode.CENTER_RAMP

    private fun settledMode(goal: PoseGoal) = if (goal == PoseGoal.STAND) Mode.STAND else Mode.CENTER

    private fun runRamp(nowNs: Long) {
        // Channels with no pulses start one at a time, 300 ms apart. The target goes straight to the pose,
        // but the Maestro's speed cap (see applyLimits) is what the servo actually follows, so it slews.
        if (startQueue.isNotEmpty() && nowNs >= nextStartNs) {
            val i = startQueue.removeFirst()
            ramp[i] = poseTarget[i].toDouble()
            held[i] = poseTarget[i]
            nextStartNs = nowNs + STAND_START_GAP_NS
        }
        // Channels already running ramp from where they are, at most 45°/s.
        var settled = startQueue.isEmpty()
        for (i in 0 until n) {
            if (ramp[i] == 0.0) continue
            val target = poseTarget[i].toDouble()
            ramp[i] = if (ramp[i] < target) min(ramp[i] + rampStep[i], target) else max(ramp[i] - rampStep[i], target)
            held[i] = ramp[i].roundToInt()
            if (ramp[i] != target) settled = false
        }
        if (settled) {
            mode = settledMode(poseGoal)
            standSinceNs = nowNs
            nextReadbackNs = nowNs + STAND_SETTLE_NS
        }
    }

    /**
     * The Maestro's default limits would quietly stop the legs short, so check it's where it was told to be.
     * A servo under the speed cap is still slewing for a while after the targets have arrived, so a
     * mismatch is only reported once it has had time to get there.
     */
    private fun checkStandReadback(nowNs: Long) {
        if (standChecked || nowNs < nextReadbackNs) return
        val clamps = ArrayList<String>()
        for (i in 0 until n) {
            val at = link.readTarget(channelOf(i))
            if (abs(at - held[i]) > READBACK_TOLERANCE_Q) {
                clamps += "${joints[i].label} is at ${at / 4} µs, told ${held[i] / 4} µs"
            }
        }
        standClamps = clamps
        if (clamps.isEmpty() || nowNs - standSinceNs >= READBACK_GIVE_UP_NS) {
            standChecked = true
            maestroErrors = link.readErrors()
        } else {
            nextReadbackNs = nowNs + READBACK_RETRY_NS
        }
    }

    // ---- walk ----

    private fun beginWalk() {
        val blockers = walkBlockers()
        if (blockers.isNotEmpty()) {
            refuse("Walk is blocked: ${blockers.first()}")
            return
        }
        controller.reset()
        stats.resetCounts()
        mode = Mode.WALK
        reason = ""
    }

    // ---- what the page sees ----

    private fun buildStatus(nowNs: Long) = Status(
        policy = policyText,
        mode = mode,
        reason = reason,
        note = note,
        error = lastError,
        holdLeftS = if (mode == Mode.STOP_HOLD) (holdUntilNs - nowNs) / 1e9 else 0.0,
        loopHz = stats.hz,
        worstTickMs = stats.worstMs,
        slowTicks = stats.slowTicks,
        missedTicks = stats.missedTicks,
        gravity = sample.gravityB.copyOf(),
        gyro = sample.gyro.copyOf(),
        acc = sample.acc.copyOf(),
        imuAgeMs = if (sample.ageNs == Long.MAX_VALUE) -1.0 else sample.ageNs / 1e6,
        command = command.copyOf(),
        keys = activeKeys,
        phase = controller.phase,
        pulsesUs = if (mode == Mode.DRY_RUN || mode == Mode.WALK) pulses.copyOf() else DoubleArray(n) { held[it] / 4.0 },
        sendingQ = held.copyOf(),
        maestroConnected = link.connected,
        maestroStatus = link.status,
        maestroChannels = link.channelCount,
        maestroErrors = maestroErrors,
        golden = golden,
        goldenError = goldenError,
        sensors = sensorsInfo,
        minSensorHz = MIN_SENSOR_HZ,
        sensorHzFloor = SENSOR_HZ_FLOOR,
        sensorProblems = sensorProblems(),
        checks = checks.state,
        mount = calibration.mount,
        pinsStartAtOne = calibration.pinsStartAtOne,
        centerAtStand = calibration.centerAtStand,
        setupConfirmed = calibration.setupConfirmed,
        maxTrimDeg = MAX_TRIM_DEG,
        limitDegS = LIMIT_DEG_S,
        joints = List(n) { i ->
            val j = joints[i]
            JointStatus(
                index = i,
                id = j.id,
                label = j.label,
                pin = j.printedPin,
                channel = channelOf(i),
                direction = j.direction,
                trimDeg = j.trimRad / DEG,
                travelDeg = j.travelDeg,
                confirmed = calibration.confirmed[i],
                side = sideOf(i),
                standUs = pulseUs(j, j.standRad.coerceIn(j.minRad, j.maxRad)),
                centerUs = pulseUs(j, j.centerRad.coerceIn(j.minRad, j.maxRad)),
            )
        },
        jogJoint = jogJoint,
        jogOffsetDeg = jogOffsetRad / DEG,
        jogPositionUs = if (jogPositionQ < 0) -1.0 else jogPositionQ / 4.0,
        jogClamped = jogClamped,
        unstarted = if (mode == Mode.STAND_PLACE) unstartedLabels else emptyList(),
        stillToStart = startQueue.size,
        standChecked = standChecked,
        standClamps = standClamps,
        limpTested = calibration.limpTested,
        jogBlockers = jogBlockers(),
        centerBlockers = centerBlockers(),
        standBlockers = standBlockers(),
        walkBlockers = walkBlockers(),
    )

    companion object {
        const val STOP_HOLD_NS = 10_000_000_000L
        const val CONNECTION_LOST_NS = 2_000_000_000L
        const val SENSOR_STALE_NS = 200_000_000L
        const val STAND_START_GAP_NS = 300_000_000L
        const val STAND_SETTLE_NS = 500_000_000L
        const val READBACK_RETRY_NS = 300_000_000L
        // Long enough for a servo to slew the whole way across under the speed cap.
        const val READBACK_GIVE_UP_NS = 6_000_000_000L
        const val STAND_RAMP_DEG_S = 45.0
        /** What the Maestro's own speed cap works out to, outside of walking. */
        const val LIMIT_DEG_S = 90.0
        private const val LIMIT_RAMP_STEPS = 3
        const val READBACK_TOLERANCE_Q = 4 // 1 µs
        const val MIN_SENSOR_HZ = 100.0
        // A 100 Hz sensor counted over 1 s reads 99 or so: that's the measurement, not a slow sensor.
        const val SENSOR_HZ_FLOOR = MIN_SENSOR_HZ * 0.97
        private const val MIN_LOOP_RATE = 0.96
        private const val NOTE_NS = 5_000_000_000L
        private const val SENSOR_INFO_TICKS = 25L
        private const val PUBLISH_TICKS = 5L
        private const val JOG_READBACK_TICKS = 25L
        const val MAX_TRIM_DEG = 60.0
        private const val MIN_TRAVEL_DEG = 60.0
        private const val MAX_TRAVEL_DEG = 360.0
        private const val DEG = PI / 180.0
        // Centering is a bench step, before the phone's mount has been checked, and a servo holding its
        // middle with the feet off the ground isn't straining. A wrong mount must not limp it mid-setup.
        private val TILT_GUARDED = setOf(Mode.STAND_RAMP, Mode.STAND, Mode.WALK, Mode.STOP_HOLD)
        private val SENSOR_GUARDED = setOf(Mode.STAND_RAMP, Mode.STAND, Mode.WALK)
    }
}
