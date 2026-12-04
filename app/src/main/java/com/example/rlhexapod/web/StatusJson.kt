package com.example.rlhexapod.web

import com.example.rlhexapod.control.Status
import com.example.rlhexapod.imu.SensorInfo
import org.json.JSONArray
import org.json.JSONObject

object StatusJson {
    fun build(s: Status, batteryPercent: Int): String {
        val golden = JSONObject()
        val g = s.golden
        when {
            g != null -> golden
                .put("state", if (g.ok) "pass" else "fail")
                .put("steps", g.steps)
                .put("worst", numbers(g.worst))
                .put("limits", numbers(g.limits))
            s.goldenError.isNotEmpty() -> golden.put("state", "error").put("error", s.goldenError)
            else -> golden.put("state", "running")
        }
        return JSONObject()
            .put("policy", s.policy)
            .put("mode", s.mode.name)
            .put("reason", s.reason)
            .put("note", s.note)
            .put("error", s.error)
            .put("holdLeftS", finite(s.holdLeftS))
            .put("loop", JSONObject()
                .put("hz", finite(s.loopHz))
                .put("worstMs", finite(s.worstTickMs))
                .put("slow", s.slowTicks)
                .put("missed", s.missedTicks))
            .put("imu", JSONObject()
                .put("gravity", numbers(s.gravity))
                .put("gyro", numbers(s.gyro))
                .put("acc", numbers(s.acc))
                .put("ageMs", finite(s.imuAgeMs)))
            .put("command", numbers(s.command))
            .put("keys", s.keys)
            .put("phase", finite(s.phase))
            .put("pulses", numbers(s.pulsesUs))
            .put("sending", JSONArray(s.sendingQ.map { it / 4.0 }))
            .put("maestro", JSONObject()
                .put("connected", s.maestroConnected)
                .put("text", s.maestroStatus)
                .put("channels", s.maestroChannels)
                .put("errors", s.maestroErrors))
            .put("golden", golden)
            .put("sensors", JSONObject()
                .put("gyro", sensor(s.sensors.gyro))
                .put("gravity", sensor(s.sensors.gravity))
                .put("accel", sensor(s.sensors.accel))
                .put("requiredHz", finite(s.minSensorHz))
                .put("floorHz", finite(s.sensorHzFloor))
                .put("biasReady", s.sensors.biasReady)
                .put("biasText", s.sensors.biasStatus)
                .put("bias", numbers(s.sensors.bias))
                .put("problems", JSONArray(s.sensorProblems))
                .put("checks", JSONObject()
                    .put("flat", s.checks.flat)
                    .put("nose", s.checks.noseDown)
                    .put("left", s.checks.leftDown)
                    .put("turn", s.checks.turnLeft))
                .put("mount", JSONObject().put("front", s.mount.front).put("left", s.mount.left)))
            .put("pinsStartAtOne", s.pinsStartAtOne)
            .put("centerAtStand", s.centerAtStand)
            .put("setupConfirmed", s.setupConfirmed)
            .put("maxTrimDeg", finite(s.maxTrimDeg))
            .put("limitDegS", finite(s.limitDegS))
            .put("joints", JSONArray(s.joints.map { j ->
                JSONObject()
                    .put("i", j.index)
                    .put("label", j.label)
                    .put("pin", j.pin)
                    .put("channel", j.channel)
                    .put("direction", j.direction)
                    .put("trimDeg", finite(j.trimDeg))
                    .put("travelDeg", finite(j.travelDeg))
                    .put("confirmed", j.confirmed)
                    .put("side", j.side.toString())
                    .put("standUs", finite(j.standUs))
                    .put("centerUs", finite(j.centerUs))
            }))
            .put("jog", JSONObject()
                .put("joint", s.jogJoint)
                .put("offsetDeg", finite(s.jogOffsetDeg))
                .put("positionUs", finite(s.jogPositionUs))
                .put("clamped", s.jogClamped))
            .put("stand", JSONObject()
                .put("unstarted", JSONArray(s.unstarted))
                .put("stillToStart", s.stillToStart)
                .put("checked", s.standChecked)
                .put("clamps", JSONArray(s.standClamps)))
            .put("limpTested", s.limpTested)
            .put("blockers", JSONObject()
                .put("jog", JSONArray(s.jogBlockers))
                .put("center", JSONArray(s.centerBlockers))
                .put("stand", JSONArray(s.standBlockers))
                .put("walk", JSONArray(s.walkBlockers)))
            .put("battery", batteryPercent)
            .toString()
    }

    private fun sensor(i: SensorInfo) = JSONObject()
        .put("present", i.present)
        .put("name", i.name)
        .put("vendor", i.vendor)
        .put("hz", finite(i.hz))

    // JSON has no NaN, and a broken value must still reach the page rather than kill the readout.
    private fun finite(v: Double) = if (v.isFinite()) v else -1.0

    private fun numbers(v: DoubleArray) = JSONArray().also { a -> v.forEach { a.put(finite(it)) } }

    private fun numbers(m: Map<String, Double>) = JSONObject().also { o -> m.forEach { (k, v) -> o.put(k, finite(v)) } }
}
