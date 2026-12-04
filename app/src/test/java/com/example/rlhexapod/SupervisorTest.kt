package com.example.rlhexapod

import com.example.rlhexapod.control.Mode
import com.example.rlhexapod.control.Status
import com.example.rlhexapod.control.Supervisor
import com.example.rlhexapod.control.UiCommand
import com.example.rlhexapod.imu.ImuSample
import com.example.rlhexapod.imu.ImuSource
import com.example.rlhexapod.imu.Mount
import com.example.rlhexapod.imu.SensorInfo
import com.example.rlhexapod.imu.SensorsInfo
import com.example.rlhexapod.robot.GoldenResult
import com.example.rlhexapod.robot.Policy
import com.example.rlhexapod.robot.pulseUs
import com.example.rlhexapod.robot.quarterUs
import com.example.rlhexapod.servo.ServoLink
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.IOException
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos

private class FakeLink : ServoLink {
    override var connected = true
    override var channelCount = 18
    override var status = "fake"
    val targets = IntArray(24)
    var writes = 0
    var failWrites = false
    var maestroMaxQ = Int.MAX_VALUE // the Maestro's own limit: it clamps what it is told
    var speed = -1
    var acceleration = -1
    var limitWrites = 0

    override fun writeLimits(speed: Int, acceleration: Int) {
        if (failWrites) throw IOException("cable out")
        this.speed = speed
        this.acceleration = acceleration
        limitWrites++
    }

    override fun write(targetsByChannel: IntArray) {
        if (failWrites) throw IOException("cable out")
        writes++
        for (i in targetsByChannel.indices) targets[i] = minOf(targetsByChannel[i], maestroMaxQ)
    }

    override fun readTarget(channel: Int) = targets[channel]
    override fun readErrors() = 0
    override fun fail(why: String) {
        connected = false
    }
}

private class FakeImu : ImuSource {
    val gravity = doubleArrayOf(0.0, 0.0, -1.0)
    val gyro = DoubleArray(3)
    var ageNs = 1_000_000L
    var gyroHz = 400.0
    var gravityHz = 400.0
    var hasGyro = true
    var biasReady = true
    var recalibrated = 0
    override var mount = Mount()

    override fun read(into: ImuSample, nowNs: Long) {
        gravity.copyInto(into.gravityB)
        gyro.copyInto(into.gyro)
        into.ageNs = ageNs
    }

    override fun info() = SensorsInfo(
        gyro = SensorInfo(hasGyro, "gyro", "test", if (hasGyro) gyroHz else 0.0),
        gravity = SensorInfo(true, "gravity", "test", gravityHz),
        accel = SensorInfo(true, "accel", "test", 400.0),
        biasReady = biasReady,
        biasStatus = "",
        bias = DoubleArray(3),
    )

    override fun recalibrateGyro() {
        recalibrated++
    }
}

private class CountingPolicy : Policy {
    var calls = 0
    var failure: Throwable? = null
    var value = 0.5f
    override fun run(obs: FloatArray, action: FloatArray) {
        failure?.let { throw it }
        calls++
        action.fill(value)
    }
}

class SupervisorTest {
    private val cfg = Fixtures.config
    private val joints = cfg.joints
    private val link = FakeLink()
    private val imu = FakeImu()
    private val policy = CountingPolicy()
    private var savedJson: String? = null
    private fun newSupervisor(saved: String? = null) =
        Supervisor(cfg, Fixtures.motion, policy, link, imu, { savedJson = it }, saved)

    private val sup = newSupervisor()
    private var now = 1_000_000_000_000L
    private val tab = Any()

    private var tickNs = 20_000_000L
    private val second = 50

    // The page's connection, alive unless a test says otherwise.
    private var pageAlive = true

    private fun ticks(count: Int) = repeat(count) {
        if (pageAlive) sup.keys.heard(now)
        now += tickNs
        sup.tick(now)
        sup.stats.record(now, now + 1_000_000L, 0)
    }

    private fun post(c: UiCommand) {
        sup.post(c)
        ticks(1)
    }

    private fun status(): Status {
        ticks(5)
        return sup.status!!
    }

    private val mode get() = status().mode
    private fun channel(joint: Int) = joints[joint].printedPin - 1
    private fun sentTo(joint: Int) = link.targets[channel(joint)]
    // The servo middle defaults to the standing pose, so a joint's stand pulse is read through that center.
    private fun standQ(joint: Int) = joints[joint].let { quarterUs(pulseUs(it.copy(centerRad = it.standRad), it.standRad)) }
    private fun allOff() = (0 until 18).all { link.targets[it] == 0 }
    private fun holdKeys(k: String) = sup.keys.onKeys(tab, k, now)

    private fun passGolden() = sup.setGolden(GoldenResult(true, 320, emptyMap(), emptyMap()))

    private fun passSensorChecks() {
        fun hold(x: Double, y: Double, z: Double) {
            imu.gravity[0] = x; imu.gravity[1] = y; imu.gravity[2] = z
            ticks(30)
        }
        hold(0.0, 0.0, -1.0)
        hold(0.7, 0.0, -0.7)
        hold(0.0, 0.7, -0.7)
        hold(0.0, 0.0, -1.0)
        imu.gyro[2] = 1.0
        ticks(10)
        imu.gyro[2] = 0.0
        ticks(1)
    }

    private fun readyToJog() {
        passGolden()
        passSensorChecks()
    }

    private fun jog() {
        readyToJog()
        post(UiCommand.JogStart)
        assertEquals(Mode.JOG, mode)
    }

    private fun confirmAllJoints() {
        for (i in joints.indices) {
            post(UiCommand.JogSelect(i))
            post(UiCommand.JogConfirm(true))
        }
    }

    private fun stand() {
        jog()
        post(UiCommand.JogCenter)
        post(UiCommand.Stand)
        assertEquals(Mode.STAND_PLACE, mode)
        post(UiCommand.StandContinue)
        ticks(10 * second)
        assertEquals(Mode.STAND, mode)
        ticks(second) // the readback
    }

    private fun walk() {
        stand()
        post(UiCommand.Walk)
        assertEquals(Mode.WALK, mode)
    }

    private fun centerQ(joint: Int) = quarterUs(pulseUs(joints[joint], joints[joint].centerRad))

    private fun center() {
        readyToJog()
        post(UiCommand.CenterAll)
        ticks(20 * second)
        assertEquals(Mode.CENTER, mode)
    }

    // ---- what the servo's middle means ----

    @Test
    fun theServoMiddleIsTheStandingPoseByDefault() {
        passGolden()
        val s = status()
        assertTrue(s.centerAtStand)
        // Every channel's middle is 1500 µs, and that is the stand pose, so they are the same pulse.
        for (j in s.joints) {
            assertEquals(j.label, 1500.0, j.centerUs, 1e-6)
            assertEquals(j.label, 1500.0, j.standUs, 1e-6)
        }
    }

    @Test
    fun centeringAndStandingAreTheSamePulsesNow() {
        center()
        val centered = link.targets.copyOf()
        post(UiCommand.SetupConfirmed(true))
        post(UiCommand.Stand)
        ticks(20 * second)
        assertEquals(Mode.STAND, mode)
        assertArrayEquals(centered, link.targets)
    }

    @Test
    fun theWholeWalkingMotionStaysNearTheMiddle() {
        walk()
        var worst = 0.0
        repeat(8 * second) {
            holdKeys("W")
            ticks(1)
            for (i in joints.indices) worst = maxOf(worst, abs(sentTo(i) / 4.0 - 1500.0))
        }
        assertEquals(Mode.WALK, mode)
        assertTrue("worst was $worst µs from the middle", worst < 200.0)
    }

    @Test
    fun turningItOffGoesBackToTheExportedCenter() {
        passGolden()
        post(UiCommand.CenterAtStand(false))
        val s = status()
        assertFalse(s.centerAtStand)
        for (j in s.joints) assertEquals(j.label, 1500.0, j.centerUs, 1e-6)
        // The exported center is the model's zero pose, where a knee's stand pose needs 2078 µs.
        assertEquals(2077.8, s.joints[2].standUs, 0.5)
    }

    @Test
    fun theMiddleSettingSurvivesARestartAndClearsConfirmations() {
        jog()
        confirmAllJoints()
        post(UiCommand.CenterAtStand(false))
        assertTrue(status().joints.none { it.confirmed })
        val restarted = newSupervisor(savedJson)
        repeat(5) { restarted.tick(now) }
        assertFalse(restarted.status!!.centerAtStand)
    }

    @Test
    fun theMiddleCantChangeWhileTheRobotIsHoldingItselfUp() {
        stand()
        post(UiCommand.CenterAtStand(false))
        assertTrue(status().centerAtStand)
        assertTrue(status().note, "feet off the ground" in status().note)
    }

    @Test
    fun theJogNeverAsksForAnOffsetTheServoCantReach() {
        jog()
        post(UiCommand.JogSelect(2)) // a knee: its limits reach far past the servo's travel now
        repeat(30) { post(UiCommand.JogStep(-45.0)) }
        ticks(1)
        val s = status()
        // 135° is half the travel; the offset stops there rather than reading a number the leg never goes to.
        assertEquals(-135.0, s.jogOffsetDeg, 1.0)
        assertEquals(500.0 * 4, sentTo(2).toDouble(), 2.0)
        assertFalse("the leg really is where it was told", s.jogClamped)
    }

    // ---- centering every servo at once ----

    @Test
    fun centeringHoldsEveryServoAtItsCenter() {
        center()
        for (i in joints.indices) assertEquals(joints[i].label, centerQ(i), sentTo(i))
    }

    @Test
    fun centeringNeedsTheBoardAndTheGoldenTestButNoneOfTheSetup() {
        // No sensor checks, no confirmations, straight from a cold start.
        passGolden()
        assertTrue(status().centerBlockers.isEmpty())
        post(UiCommand.CenterAll)
        assertEquals(Mode.CENTER_RAMP, mode)
    }

    @Test
    fun centeringWaitsForTheGoldenTest() {
        post(UiCommand.CenterAll)
        assertEquals(Mode.DRY_RUN, mode)
        assertTrue(status().centerBlockers.any { "golden" in it })
    }

    @Test
    fun centeringNeverAsksForTheLegsToBePlacedByHand() {
        passGolden()
        post(UiCommand.CenterAll)
        assertNotEquals(Mode.STAND_PLACE, mode)
    }

    @Test
    fun standingFromCenterDoesntNeedTheLegsPlaced() {
        center()
        post(UiCommand.SetupConfirmed(true))
        post(UiCommand.Stand)
        assertNotEquals("every channel is already running, so there is nothing to place", Mode.STAND_PLACE, mode)
        ticks(20 * second)
        assertEquals(Mode.STAND, mode)
        for (i in joints.indices) assertEquals(joints[i].label, standQ(i), sentTo(i))
    }

    @Test
    fun jogAndDryRunAreBothReachableFromCenter() {
        center()
        post(UiCommand.JogStart)
        assertEquals(Mode.JOG, mode)
        post(UiCommand.CenterAll)
        ticks(20 * second)
        post(UiCommand.DryRun)
        assertEquals(Mode.DRY_RUN, mode)
        assertTrue(allOff())
    }

    // ---- the speed cap on the board ----

    @Test
    fun theBoardIsCappedUntilItWalks() {
        center()
        assertTrue("a real cap", link.speed > 0)
        assertTrue("a real cap", link.acceleration > 0)
        post(UiCommand.SetupConfirmed(true))
        post(UiCommand.Stand)
        ticks(20 * second)
        post(UiCommand.LimpTested(true))
        post(UiCommand.Walk)
        assertEquals(Mode.WALK, mode)
        assertEquals("no cap while walking", 0, link.speed)
        assertEquals(0, link.acceleration)
    }

    @Test
    fun theCapComesBackAfterAWalkStops() {
        walk()
        assertEquals(0, link.speed)
        post(UiCommand.Stop("test"))
        assertTrue(link.speed > 0)
    }

    @Test
    fun theCapIsOnlyWrittenWhenItChanges() {
        center()
        val writes = link.limitWrites
        ticks(2 * second)
        assertEquals(writes, link.limitWrites)
    }

    // ---- setting a center without counting degrees ----

    @Test
    fun thisIsTheCenterFoldsTheOffsetIntoTheTrim() {
        jog()
        post(UiCommand.JogSelect(2))
        post(UiCommand.JogStep(15.0))
        post(UiCommand.JogSetCenter)
        assertEquals("the offset is spent", 0.0, status().jogOffsetDeg, 1e-9)
        assertEquals(15.0, status().joints[2].trimDeg, 1e-6)
        // The joint stays exactly where it was, and that is now its center.
        assertEquals((1500 + 15.0 / 270 * 2000) * 4, sentTo(2).toDouble(), 2.0)
        post(UiCommand.JogCenter)
        assertEquals((1500 + 15.0 / 270 * 2000) * 4, sentTo(2).toDouble(), 2.0)
    }

    @Test
    fun thisIsTheCenterFollowsTheDirection() {
        jog()
        post(UiCommand.JogSelect(2))
        post(UiCommand.JogReverse)
        post(UiCommand.JogStep(15.0))
        post(UiCommand.JogSetCenter)
        assertEquals(-15.0, status().joints[2].trimDeg, 1e-6)
        assertEquals((1500 - 15.0 / 270 * 2000) * 4, sentTo(2).toDouble(), 2.0)
    }

    @Test
    fun thisIsTheCenterStopsAtTheTrimLimit() {
        jog()
        post(UiCommand.JogSelect(1)) // a hip lift, which can still swing further than the trim limit
        repeat(8) { post(UiCommand.JogStep(45.0)) } // far past ±60°
        post(UiCommand.JogSetCenter)
        assertEquals(Supervisor.MAX_TRIM_DEG, status().joints[1].trimDeg, 1e-6)
        assertTrue(status().note, "tooth" in status().note)
    }

    @Test
    fun theStandAngleIsReachableOneJointAtATime() {
        jog()
        post(UiCommand.JogSelect(2))
        post(UiCommand.JogStep(30.0))
        assertNotEquals(standQ(2), sentTo(2))
        post(UiCommand.JogStandPose)
        assertEquals(standQ(2), sentTo(2))
        assertEquals("Every other channel is still off", standQ(2), link.targets.sum())
    }

    // ---- mirroring a side ----

    @Test
    fun mirroringASideFlipsOnlyThatSide() {
        passGolden()
        post(UiCommand.MirrorSide(left = true))
        val s = status()
        for (j in s.joints) {
            assertEquals(j.label, if (j.side == 'L') -1 else 1, j.direction)
        }
        assertEquals(9, s.joints.count { it.direction < 0 })
    }

    @Test
    fun mirroringASideClearsEveryConfirmation() {
        jog()
        confirmAllJoints()
        post(UiCommand.MirrorSide(left = false))
        assertTrue(status().joints.none { it.confirmed })
    }

    @Test
    fun mirroringASideSurvivesARestart() {
        passGolden()
        post(UiCommand.MirrorSide(left = true))
        val restarted = newSupervisor(savedJson)
        repeat(5) { restarted.tick(now) }
        for (j in restarted.status!!.joints) {
            assertEquals(j.label, if (j.side == 'L') -1 else 1, j.direction)
        }
    }

    @Test
    fun aSideCantBeFlippedWhileStanding() {
        stand()
        post(UiCommand.MirrorSide(left = true))
        assertTrue(status().joints.none { it.direction < 0 })
    }

    // ---- the setup marks are a record, not a key ----

    @Test
    fun theSetupCheckboxIsRememberedButGatesNothing() {
        jog()
        assertTrue("nothing was blocking it before the tick either", status().standBlockers.isEmpty())
        post(UiCommand.SetupConfirmed(true))
        assertTrue(status().setupConfirmed)
        assertTrue(status().standBlockers.isEmpty())
        post(UiCommand.Stand)
        assertEquals(Mode.STAND_PLACE, mode)
        post(UiCommand.StandContinue)
        ticks(20 * second)
        assertEquals(Mode.STAND, mode)
    }

    @Test
    fun theSetupCheckboxSurvivesARestartButNotARewire() {
        jog()
        post(UiCommand.SetupConfirmed(true))
        assertTrue(newSupervisor(savedJson).also { s -> repeat(5) { s.tick(now) } }.status!!.setupConfirmed)
        post(UiCommand.PinsStartAtOne(false))
        assertFalse("a different channel map isn't the one that was checked", status().setupConfirmed)
    }

    @Test
    fun theSetupCheckboxCanBeTakenBack() {
        jog()
        post(UiCommand.SetupConfirmed(true))
        post(UiCommand.SetupConfirmed(false))
        assertFalse(status().setupConfirmed)
    }

    // ---- dry run ----

    @Test
    fun startsInDryRun() = assertEquals(Mode.DRY_RUN, mode)

    @Test
    fun dryRunNeverMovesAServoButThePulsesFollowTheKeys() {
        passGolden()
        ticks(10)
        val still = status().pulsesUs
        for (i in joints.indices) assertEquals(standQ(i) / 4.0, still[i], 1e-9)
        ticks(10)
        assertArrayEquals("No key: steady", still, status().pulsesUs, 0.0)
        assertTrue(allOff())

        repeat(10) {
            holdKeys("W")
            ticks(5)
        }
        assertTrue("The policy ran", policy.calls > 0)
        assertFalse("W moved the pulses", still.contentEquals(status().pulsesUs))
        assertTrue("Dry run still sends nothing", allOff())
    }

    @Test
    fun dryRunWorksWithNoMaestro() {
        link.connected = false
        holdKeys("W")
        ticks(5)
        assertTrue(policy.calls > 0)
        assertEquals(0, link.writes)
    }

    // ---- gates ----

    @Test
    fun servosAreBlockedUntilTheGoldenTestPasses() {
        passSensorChecks()
        post(UiCommand.JogStart)
        assertEquals(Mode.DRY_RUN, mode)
        sup.setGolden(GoldenResult(false, 320, emptyMap(), emptyMap()))
        post(UiCommand.JogStart)
        assertEquals(Mode.DRY_RUN, mode)
        assertTrue(status().jogBlockers.any { "golden" in it })
    }

    @Test
    fun aFailedGoldenTestSendsOnlyZerosWhateverElseHappens() {
        stand()
        assertFalse(allOff())
        sup.setGolden(GoldenResult(false, 320, emptyMap(), emptyMap()))
        ticks(1)
        assertTrue(allOff())
    }

    @Test
    fun theSensorChecksDontHoldTheJogBack() {
        passGolden()
        assertFalse(status().checks.passed)
        post(UiCommand.JogStart)
        assertEquals("the live checks report themselves; they don't gate a move", Mode.JOG, mode)
        assertTrue(status().jogBlockers.isEmpty())
    }

    @Test
    fun aMissingGyroStopsAtTheSensorsScreen() {
        imu.hasGyro = false
        readyToJog()
        ticks(30)
        post(UiCommand.JogStart)
        assertEquals(Mode.DRY_RUN, mode)
        assertTrue(status().sensorProblems.any { "no TYPE_GYROSCOPE" in it })
    }

    @Test
    fun aSlowSensorStopsAtTheSensorsScreen() {
        imu.gravityHz = 60.0
        readyToJog()
        ticks(30)
        post(UiCommand.JogStart)
        assertEquals(Mode.DRY_RUN, mode)
        assertTrue(status().sensorProblems.any { "60 Hz" in it })
    }

    @Test
    fun aNominal100HzSensorIsntBlockedByCountingJitter() {
        imu.gravityHz = 99.2
        imu.gyroHz = 99.6
        readyToJog()
        ticks(30)
        assertTrue(status().sensorProblems.isEmpty())
        post(UiCommand.JogStart)
        assertEquals(Mode.JOG, mode)
    }

    @Test
    fun jogNeedsTheMaestro() {
        readyToJog()
        link.connected = false
        post(UiCommand.JogStart)
        assertEquals(Mode.DRY_RUN, mode)
    }

    @Test
    fun walkNeedsStandFirst() {
        jog()
        post(UiCommand.Walk)
        assertEquals(Mode.JOG, mode)
        assertTrue(status().walkBlockers.any { "Stand" in it })
    }

    @Test
    fun standDoesntNeedTheJointsConfirmed() {
        jog()
        assertTrue(status().joints.none { it.confirmed })
        assertTrue(status().standBlockers.isEmpty())
        post(UiCommand.Stand)
        assertEquals(Mode.STAND_PLACE, mode)
    }

    @Test
    fun walkDoesntNeedTheLimpTestTicked() {
        stand()
        assertFalse(status().limpTested)
        post(UiCommand.Walk)
        assertEquals(Mode.WALK, mode)
    }

    @Test
    fun walkNeedsTheGyroBias() {
        stand()
        imu.biasReady = false
        ticks(30)
        post(UiCommand.Walk)
        assertEquals(Mode.STAND, mode)
    }

    @Test
    fun walkNeedsAHealthyLoop() {
        stand()
        tickNs = 40_000_000L // 25 Hz
        ticks(2 * second)
        post(UiCommand.Walk)
        assertEquals(Mode.STAND, mode)
        assertTrue(status().walkBlockers.any { "25 Hz" in it })
    }

    @Test
    fun aDipInTheLoopDoesntStopAWalkAlreadyGoing() {
        walk()
        tickNs = 40_000_000L
        ticks(2 * second)
        assertEquals(Mode.WALK, mode)
    }

    // ---- jog ----

    @Test
    fun jogStartsAtTheCenterPulseOnOneJointOnly() {
        jog()
        post(UiCommand.JogSelect(2)) // a knee: stand angle 78°
        ticks(1)
        assertEquals("Center, not the stand angle", 6000, sentTo(2))
        assertEquals("Every other channel is off", 6000, link.targets.sum())
    }

    @Test
    fun theCenterPulseDoesntDependOnDirection() {
        jog()
        post(UiCommand.JogSelect(2))
        post(UiCommand.JogReverse)
        ticks(1)
        assertEquals(6000, sentTo(2))
    }

    @Test
    fun stepsAreInJointDegrees() {
        jog()
        post(UiCommand.JogSelect(2))
        post(UiCommand.JogStep(15.0))
        ticks(1)
        // 15° of 270° travel over 2000 µs is 111.1 µs.
        assertEquals((1500 + 15.0 / 270 * 2000) * 4, sentTo(2).toDouble(), 2.0)
        post(UiCommand.JogStep(-5.0))
        ticks(1)
        assertEquals((1500 + 10.0 / 270 * 2000) * 4, sentTo(2).toDouble(), 2.0)
    }

    @Test
    fun reversingGoesBackToCenterRatherThanSwingingAcross() {
        jog()
        post(UiCommand.JogSelect(2))
        post(UiCommand.JogStep(15.0))
        post(UiCommand.JogReverse)
        ticks(1)
        assertEquals(6000, sentTo(2))
        post(UiCommand.JogStep(15.0))
        ticks(1)
        assertEquals((1500 - 15.0 / 270 * 2000) * 4, sentTo(2).toDouble(), 2.0)
    }

    @Test
    fun jogStopsAtTheJointLimit() {
        jog()
        post(UiCommand.JogSelect(0)) // hip swing: ±0.663 rad
        repeat(20) { post(UiCommand.JogStep(15.0)) }
        ticks(1)
        assertEquals(quarterUs(pulseUs(joints[0], joints[0].maxRad)), sentTo(0))
        post(UiCommand.JogStep(-15.0))
        ticks(1)
        assertTrue("One step back from the limit moves at once", sentTo(0) < quarterUs(pulseUs(joints[0], joints[0].maxRad)))
    }

    @Test
    fun trimMovesThePulseAndClearsTheConfirmation() {
        jog()
        post(UiCommand.JogSelect(3))
        post(UiCommand.JogConfirm(true))
        post(UiCommand.JogTrim(2.0))
        ticks(1)
        assertEquals((1500 + 2.0 / 270 * 2000) * 4, sentTo(3).toDouble(), 2.0)
        assertFalse(status().joints[3].confirmed)
    }

    @Test
    fun travelRescalesTheStep() {
        jog()
        post(UiCommand.JogSelect(3))
        post(UiCommand.JogTravel(180.0, allJoints = false))
        post(UiCommand.JogStep(15.0))
        ticks(1)
        assertEquals((1500 + 15.0 / 180 * 2000) * 4, sentTo(3).toDouble(), 2.0)
        assertEquals(270.0, status().joints[4].travelDeg, 0.0)
    }

    @Test
    fun pinsToggleMovesTheChannelAndClearsEveryConfirmation() {
        jog()
        confirmAllJoints()
        post(UiCommand.JogSelect(0)) // printed pin 4
        ticks(1)
        assertEquals(6000, link.targets[3])
        post(UiCommand.PinsStartAtOne(false))
        ticks(1)
        assertEquals(0, link.targets[3])
        assertEquals(6000, link.targets[4])
        assertTrue(status().joints.none { it.confirmed })
    }

    @Test
    fun pinsFollowTheRobotsWiring() {
        // Left side front to back, then right. On each leg: coxa, femur, tibia.
        val legs = listOf("L1 Front Left", "L2 Middle Left", "L3 Rear Left", "R1 Front Right", "R2 Middle Right", "R3 Rear Right")
        val wiring = legs.flatMap { leg -> listOf("Hip Swing", "Hip Lift", "Knee").map { "$leg Leg $it" } }
        assertEquals((1..18).toList(), cfg.joints.map { it.printedPin }.sorted())
        assertEquals(wiring, cfg.joints.sortedBy { it.printedPin }.map { it.label })
    }

    @Test
    fun confirmationsDontSurviveAWiringChange() {
        val saved = JSONObject(savedConfirmedJson())
        val otherWiring = saved.put("pins", JSONArray(List(18) { it + 1 })).toString()
        val noWiring = saved.apply { remove("pins") }.toString()
        for (json in listOf(otherWiring, noWiring)) {
            val restarted = newSupervisor(json)
            repeat(6) {
                now += tickNs
                restarted.tick(now)
            }
            assertTrue(restarted.status!!.joints.none { it.confirmed })
        }
    }

    @Test
    fun aPinPastTheLastChannelIsNeverSent() {
        jog()
        post(UiCommand.PinsStartAtOne(false)) // printed pin 18 would be channel 18 on a 0-17 board
        post(UiCommand.JogSelect(11))
        ticks(1)
        assertEquals("Nothing to send to", 0, link.targets.sum())
        assertTrue(status().jogBlockers.any { "channel this board doesn't have" in it })
    }

    @Test
    fun seesTheMaestroClampingOnTheJogScreen() {
        link.maestroMaxQ = 8000 // the default 2000 µs limit
        jog()
        post(UiCommand.CenterAtStand(false)) // the exported center, where a knee runs past 2000 µs
        post(UiCommand.JogSelect(2))
        repeat(10) { post(UiCommand.JogStep(15.0)) } // past 2000 µs
        ticks(30)
        assertTrue(status().jogClamped)
    }

    @Test
    fun calibrationSurvivesARestart() {
        jog()
        post(UiCommand.JogSelect(4))
        post(UiCommand.JogReverse)
        post(UiCommand.JogTrim(3.0))
        post(UiCommand.JogTravel(200.0, false))
        post(UiCommand.JogConfirm(true))
        post(UiCommand.LimpTested(true))
        val restarted = newSupervisor(savedJson)
        restarted.tick(now)
        repeat(5) {
            now += tickNs
            restarted.tick(now)
        }
        val j = restarted.status!!.joints[4]
        assertEquals(-1, j.direction)
        assertEquals(3.0, j.trimDeg, 1e-9)
        assertEquals(200.0, j.travelDeg, 1e-9)
        assertTrue(j.confirmed)
        assertTrue(restarted.status!!.checks.passed)
        assertTrue(restarted.status!!.limpTested)
    }

    @Test
    fun aBrokenSaveFallsBackToTheDefaults() {
        val fresh = newSupervisor("{ not json")
        repeat(5) {
            now += tickNs
            fresh.tick(now)
        }
        assertEquals(1, fresh.status!!.joints[4].direction)
    }

    // ---- stand ----

    @Test
    fun standFromNoPulsesWaitsForTheUser() {
        jog()
        confirmAllJoints()
        post(UiCommand.DryRun)
        post(UiCommand.Stand)
        val s = status()
        assertEquals(Mode.STAND_PLACE, s.mode)
        assertEquals(18, s.unstarted.size)
        ticks(2 * second)
        assertTrue("Nothing starts until the user says the legs are placed", allOff())
    }

    @Test
    fun channelsWithNoPulsesStartOneAtATime300MsApart() {
        jog()
        confirmAllJoints()
        post(UiCommand.DryRun)
        post(UiCommand.Stand)
        ticks(5)
        sup.post(UiCommand.StandContinue)

        val startedAt = ArrayList<Long>()
        var running = 0
        while (running < 18) {
            if (pageAlive) sup.keys.heard(now)
            now += tickNs
            sup.tick(now)
            val count = (0 until 18).count { link.targets[it] != 0 }
            assertTrue("Never two at once", count - running <= 1)
            if (count > running) startedAt += now
            running = count
        }
        val gaps = startedAt.zipWithNext { a, b -> b - a }
        assertTrue("$gaps", gaps.all { it >= Supervisor.STAND_START_GAP_NS })
        assertTrue("$gaps", gaps.all { it <= Supervisor.STAND_START_GAP_NS + tickNs })
        for (j in joints.indices) assertEquals("Straight to its stand pulse", standQ(j), sentTo(j))
    }

    @Test
    fun aRunningChannelRampsFromItsLastTargetAtAtMost45DegPerSecond() {
        jog()
        confirmAllJoints()
        post(UiCommand.JogSelect(2)) // a knee, whose middle is its stand pose
        post(UiCommand.JogStep(45.0)) // so put it 45° away from that, to have something to ramp
        ticks(2)
        val away = sentTo(2)
        assertNotEquals(standQ(2), away)
        post(UiCommand.Stand)
        assertEquals(Mode.STAND_PLACE, mode)
        assertEquals("Only the others wait", 17, status().unstarted.size)
        assertEquals("It keeps its last target meanwhile", away, sentTo(2))

        sup.post(UiCommand.StandContinue)
        var previous = sentTo(2)
        val quartersPerDeg = 2000.0 * 4 / 270
        val maxPerTick = 45.0 * 0.02 * quartersPerDeg
        var seconds = 0.0
        while (sentTo(2) != standQ(2)) {
            ticks(1)
            val step = sentTo(2) - previous
            assertTrue("Stepped $step, at most $maxPerTick", abs(step) <= maxPerTick + 1)
            previous = sentTo(2)
            seconds += 0.02
            assertTrue("It has to get there", seconds < 10.0)
        }
        assertEquals("45° at 45°/s takes about 1 s", 1.0, seconds, 0.1)
    }

    @Test
    fun aHoldCanGoBackToStandWithoutAJump() {
        stand()
        post(UiCommand.Stop("test"))
        assertEquals(Mode.STOP_HOLD, mode)
        val before = link.targets.copyOf()
        post(UiCommand.Stand)
        val s = status()
        assertTrue(s.mode == Mode.STAND_RAMP || s.mode == Mode.STAND)
        assertArrayEquals("Already at the pose: nothing moved", before, link.targets)
    }

    @Test
    fun seesTheMaestroClampingTheStandPoseAndBlocksWalk() {
        link.maestroMaxQ = 8000 // the default 2000 µs limit: with the exported center the knees need 2078
        passGolden()
        post(UiCommand.CenterAtStand(false))
        stand()
        val s = status()
        assertTrue(s.standChecked)
        assertEquals("All six knees", 6, s.standClamps.size)
        assertTrue(s.standClamps[0], "Knee" in s.standClamps[0])
        post(UiCommand.LimpTested(true))
        post(UiCommand.Walk)
        assertEquals(Mode.STAND, mode)
        assertTrue(status().walkBlockers.any { "Min and Max" in it })
    }

    // ---- walk ----

    @Test
    fun walkSendsTheControllersPulsesInChannelOrder() {
        walk()
        val calls = policy.calls
        repeat(3) {
            holdKeys("W")
            ticks(1)
        }
        assertTrue(policy.calls > calls)
        // Stop on the tick that published, since the pulses move every tick.
        val before = sup.status
        while (sup.status === before) ticks(1)
        val s = sup.status!!
        assertNotEquals(standQ(2), sentTo(2))
        for (j in joints.indices) assertEquals(joints[j].label, s.sendingQ[j], sentTo(j))
        assertEquals("Joint 0 is printed pin 4, channel 3", s.sendingQ[0], link.targets[3])
        assertEquals("Joint 6 is printed pin 1, channel 0", s.sendingQ[6], link.targets[0])
        assertEquals("Joint 11 is printed pin 18, channel 17", s.sendingQ[11], link.targets[17])
    }

    @Test
    fun withNoCommandWalkHoldsThePoseWithoutThePolicy() {
        walk()
        val calls = policy.calls
        ticks(second)
        assertEquals(calls, policy.calls)
        for (j in joints.indices) assertEquals(standQ(j), sentTo(j))
    }

    @Test
    fun walkPressedAgainFromWalkDoesNothing() {
        walk()
        repeat(5) {
            holdKeys("W")
            ticks(1)
        }
        val phase = status().phase
        post(UiCommand.Walk)
        assertEquals(Mode.WALK, mode)
        assertTrue("Not reset", status().phase > phase)
    }

    // ---- stop means stop ----

    @Test
    fun stopHoldsTheLastPoseForTenSecondsThenLetsGo() {
        walk()
        repeat(10) {
            holdKeys("W")
            ticks(1)
        }
        post(UiCommand.Stop("test"))
        val pose = link.targets.copyOf()
        val calls = policy.calls
        assertFalse(allOff())

        ticks(9 * second)
        assertEquals(Mode.STOP_HOLD, sup.status!!.mode)
        assertArrayEquals("Still holding at 9 s", pose, link.targets)
        assertEquals("The policy doesn't run in the hold", calls, policy.calls)

        ticks(second + 5)
        assertEquals(Mode.LIMP, sup.status!!.mode)
        assertTrue("Target 0 on every channel", allOff())
    }

    @Test
    fun pressingStopAgainDoesntExtendTheHold() {
        walk()
        post(UiCommand.Stop("first"))
        ticks(9 * second)
        post(UiCommand.Stop("second"))
        ticks(second + 5)
        assertEquals(Mode.LIMP, sup.status!!.mode)
        assertTrue(sup.status!!.reason, "first" in sup.status!!.reason)
    }

    @Test
    fun walkNeverRestartsByItself() {
        walk()
        post(UiCommand.Stop("test"))
        ticks(11 * second)
        holdKeys("W")
        ticks(5)
        post(UiCommand.Walk)
        assertEquals(Mode.LIMP, mode)
        assertTrue(allOff())
    }

    @Test
    fun walkRestartsOnlyByPressingItFromStand() {
        walk()
        post(UiCommand.Stop("test"))
        ticks(2)
        post(UiCommand.Stand)
        ticks(2 * second)
        assertEquals(Mode.STAND, mode)
        ticks(second)
        post(UiCommand.Walk)
        assertEquals(Mode.WALK, mode)
    }

    @Test
    fun tiltLetsGoAtOnceWithoutTheHold() {
        walk()
        assertFalse(allOff())
        imu.gravity[2] = -cos(61.0 * PI / 180)
        ticks(1)
        assertTrue("Target 0 on the very next tick", allOff())
        assertEquals(Mode.LIMP, mode)
    }

    @Test
    fun tiltLimitIsSixtyDegrees() {
        walk()
        imu.gravity[2] = -cos(59.0 * PI / 180)
        ticks(10)
        assertEquals(Mode.WALK, mode)
    }

    @Test
    fun tiltDuringTheHoldStillLetsGoAtOnce() {
        walk()
        post(UiCommand.Stop("test"))
        imu.gravity[2] = -0.2
        ticks(1)
        assertTrue(allOff())
        assertEquals(Mode.LIMP, mode)
    }

    @Test
    fun tiltLetsGoInStandToo() {
        stand()
        imu.gravity[2] = -0.2
        ticks(1)
        assertTrue(allOff())
    }

    @Test
    fun tiltDoesntInterruptTheJog() {
        jog() // the robot might be on its back on a stand, with one servo moving
        imu.gravity[2] = 1.0
        ticks(10)
        assertEquals(Mode.JOG, mode)
    }

    @Test
    fun tiltDoesntAffectDryRun() {
        imu.gravity[2] = 1.0
        ticks(10)
        assertEquals(Mode.DRY_RUN, mode)
    }

    @Test
    fun deadManZeroesTheCommandAfter300Ms() {
        walk()
        holdKeys("W")
        ticks(5)
        assertEquals("W", status().keys.ifEmpty { sup.status!!.keys })
        holdKeys("W")
        ticks(16) // 320 ms without a key message
        val s = status()
        assertEquals("", s.keys)
        assertEquals(0.0, s.command[0], 0.0)
        val calls = policy.calls
        ticks(10)
        assertEquals("No command: the policy isn't used", calls, policy.calls)
        assertEquals("Still walking mode, holding", Mode.WALK, sup.status!!.mode)
    }

    @Test
    fun losingThePageStopsTheRobot() {
        walk()
        holdKeys("W")
        pageAlive = false
        ticks(90) // 1.8 s
        assertEquals(Mode.WALK, sup.status!!.mode)
        ticks(25)
        val s = sup.status!!
        assertEquals(Mode.STOP_HOLD, s.mode)
        assertTrue(s.reason, "connection" in s.reason)
        assertFalse("Holding, not limp yet", allOff())
        ticks(11 * second)
        assertTrue(allOff())
    }

    @Test
    fun anExceptionInTheLoopHoldsTheLastGoodPoseThenLetsGo() {
        walk()
        repeat(5) {
            holdKeys("W")
            ticks(1)
        }
        val pose = link.targets.copyOf()
        policy.failure = IllegalStateException("onnx broke")
        holdKeys("W")
        ticks(1)
        assertEquals(Mode.STOP_HOLD, status().mode)
        assertArrayEquals(pose, link.targets)
        assertTrue(sup.status!!.error, "onnx broke" in sup.status!!.error)
        ticks(11 * second)
        assertTrue(allOff())
    }

    @Test
    fun aPolicyGivingNanHoldsTheLastGoodPose() {
        walk()
        repeat(5) {
            holdKeys("W")
            ticks(1)
        }
        val pose = link.targets.copyOf()
        policy.value = Float.NaN
        holdKeys("W")
        ticks(1)
        assertEquals(Mode.STOP_HOLD, status().mode)
        assertArrayEquals("Not one channel of a half-finished pose", pose, link.targets)
    }

    @Test
    fun anExceptionFromTheSensorsStillEndsInLimp() {
        // The hold's timer can't depend on the code that threw.
        val brokenImu = object : ImuSource by imu {
            var broken = false
            override fun read(into: ImuSample, nowNs: Long) {
                if (broken) throw IllegalStateException("sensor")
                imu.read(into, nowNs)
            }
        }
        val s = Supervisor(cfg, Fixtures.motion, policy, link, brokenImu, { }, savedConfirmedJson())
        s.setGolden(GoldenResult(true, 320, emptyMap(), emptyMap()))
        fun run(count: Int) = repeat(count) {
            s.keys.heard(now)
            now += tickNs
            s.tick(now)
        }
        run(30)
        s.post(UiCommand.Stand)
        run(5)
        s.post(UiCommand.StandContinue)
        run(10 * second)
        assertEquals(Mode.STAND, s.status!!.mode)
        brokenImu.broken = true
        run(5)
        assertEquals(Mode.STOP_HOLD, s.status!!.mode)
        run(11 * second)
        assertEquals(Mode.LIMP, s.status!!.mode)
        assertTrue(allOff())
    }

    private fun savedConfirmedJson(): String {
        jog()
        confirmAllJoints()
        return savedJson!!
    }

    @Test
    fun staleSensorsStopTheRobot() {
        walk()
        imu.ageNs = 300_000_000L
        ticks(1)
        val s = status()
        assertEquals(Mode.STOP_HOLD, s.mode)
        assertTrue(s.reason, "sensors" in s.reason)
    }

    @Test
    fun aFailedUsbWriteIsAUsbError() {
        walk()
        link.failWrites = true
        ticks(1)
        assertFalse(link.connected)
        val s = status()
        assertEquals(Mode.LIMP, s.mode)
        assertTrue(s.reason, "USB" in s.reason)
    }

    @Test
    fun unpluggingIsNoticed() {
        stand()
        link.connected = false
        ticks(1)
        assertEquals(Mode.LIMP, status().mode)
    }

    @Test
    fun replugDoesntPowerAnythingByItself() {
        walk()
        link.connected = false
        ticks(5)
        link.connected = true
        link.targets.fill(1234)
        ticks(5)
        assertEquals(Mode.LIMP, sup.status!!.mode)
        assertTrue("Back to target 0", allOff())
    }

    @Test
    fun targetsGoOutEveryTickInEveryMode() {
        fun assertEveryTick() {
            val before = link.writes
            ticks(10)
            assertEquals(10, link.writes - before)
        }
        passGolden()
        assertEveryTick() // dry run
        passSensorChecks()
        post(UiCommand.JogStart)
        assertEquals(Mode.JOG, mode)
        assertEveryTick()
        confirmAllJoints()
        post(UiCommand.JogCenter)
        post(UiCommand.Stand)
        assertEquals(Mode.STAND_PLACE, mode)
        assertEveryTick()
        post(UiCommand.StandContinue)
        assertEquals(Mode.STAND_RAMP, mode)
        assertEveryTick()
        ticks(10 * second)
        assertEquals(Mode.STAND, mode)
        assertEveryTick()
        post(UiCommand.LimpTested(true))
        ticks(second)
        post(UiCommand.Walk)
        assertEquals(Mode.WALK, mode)
        assertEveryTick()
        post(UiCommand.Stop("test"))
        assertEquals(Mode.STOP_HOLD, mode)
        assertEveryTick()
        ticks(11 * second)
        assertEquals(Mode.LIMP, mode)
        assertEveryTick()
    }

    @Test
    fun shutdownLetsGo() {
        stand()
        assertFalse(allOff())
        sup.shutdown()
        assertTrue(allOff())
    }

    // ---- what must wait for a stop ----

    @Test
    fun dryRunIsRefusedWhileStanding() {
        stand()
        post(UiCommand.DryRun)
        assertEquals(Mode.STAND, mode)
        assertFalse(allOff())
    }

    @Test
    fun theMountCantChangeWhileStanding() {
        stand()
        post(UiCommand.SetMount(-2, 1))
        assertEquals(Mount(), imu.mount)
    }

    @Test
    fun aNewMountClearsTheSensorMarks() {
        readyToJog()
        assertTrue(status().checks.passed)
        post(UiCommand.SetMount(-2, 1))
        assertEquals(Mount(-2, 1), imu.mount)
        assertFalse(status().checks.passed)
    }

    @Test
    fun aMountOfOneAxisTwiceIsRefused() {
        post(UiCommand.SetMount(2, -2))
        assertEquals(Mount(), imu.mount)
        assertTrue(status().note.isNotEmpty())
    }

    @Test
    fun theGyroCantBeRecalibratedWhileWalking() {
        walk()
        post(UiCommand.RecalibrateGyro)
        assertEquals(0, imu.recalibrated)
    }

    @Test
    fun aHoldSaysToWaitRatherThanToPressStopAgain() {
        walk()
        post(UiCommand.Stop("test"))
        post(UiCommand.DryRun)
        assertEquals(Mode.STOP_HOLD, mode)
        assertTrue(status().note, "hold" in status().note)
    }

    @Test
    fun aNoteGoesAwayByItself() {
        post(UiCommand.Walk)
        assertTrue(status().note.isNotEmpty())
        ticks(6 * second)
        assertEquals("", status().note)
    }

    @Test
    fun jogCommandsAreIgnoredOutsideJog() {
        stand()
        post(UiCommand.JogReverse)
        assertEquals(1, status().joints[0].direction)
    }
}
