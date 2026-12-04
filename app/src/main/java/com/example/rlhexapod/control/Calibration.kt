package com.example.rlhexapod.control

import com.example.rlhexapod.imu.Mount
import com.example.rlhexapod.robot.Joint
import org.json.JSONArray
import org.json.JSONException
import org.json.JSONObject

/** Saved on the phone. */
fun interface CalibrationStore {
    fun save(json: String)
}

/** What the user finds out about this robot: starts from robot_config.json, whose directions are placeholders. */
class Calibration(private val defaults: List<Joint>, defaultPinsStartAtOne: Boolean) {
    private val n = defaults.size
    var pinsStartAtOne = defaultPinsStartAtOne
    val direction = IntArray(n) { defaults[it].direction }
    val trimRad = DoubleArray(n) { defaults[it].trimRad }
    val travelDeg = DoubleArray(n) { defaults[it].travelDeg }
    /**
     * Which joint angle sits at the servo's middle, 1500 µs.
     *
     * On by default: the middle is the simulator's standing pose, so a horn is mounted with the leg
     * standing and the whole walking motion lands within about ±130 µs of the middle. Off means the
     * exported config's own center, the model's zero pose, where a knee's stand pose needs 2078 µs and
     * the Maestro's factory 2000 µs limit quietly clips it.
     */
    var centerAtStand = true
    val confirmed = BooleanArray(n)
    /** Stands in for every joint's confirmation: the user says they have checked the servo setup themselves. */
    var setupConfirmed = false
    var mount = Mount()
    var checks = SensorCheckState()
    var limpTested = false

    fun joints(): List<Joint> = defaults.mapIndexed { i, j ->
        j.copy(
            direction = direction[i],
            trimRad = trimRad[i],
            travelDeg = travelDeg[i],
            centerRad = if (centerAtStand) j.standRad else j.centerRad,
        )
    }

    fun toJson(): String = JSONObject()
        .put("pinsStartAtOne", pinsStartAtOne)
        .put("centerAtStand", centerAtStand)
        .put("direction", JSONArray(direction.toList()))
        .put("trimRad", JSONArray(trimRad.toList()))
        .put("travelDeg", JSONArray(travelDeg.toList()))
        .put("confirmed", JSONArray(confirmed.toList()))
        .put("setupConfirmed", setupConfirmed)
        .put("pins", JSONArray(defaults.map { it.printedPin }))
        .put("mountFront", mount.front)
        .put("mountLeft", mount.left)
        .put("checkFlat", checks.flat)
        .put("checkNose", checks.noseDown)
        .put("checkLeft", checks.leftDown)
        .put("checkTurn", checks.turnLeft)
        .put("limpTested", limpTested)
        .toString()

    /** A file that doesn't fit this robot is ignored: the defaults are the safe side. */
    fun load(json: String?) {
        if (json == null) return
        try {
            val o = JSONObject(json)
            val dirs = o.getJSONArray("direction")
            if (dirs.length() != n) return
            val trims = o.getJSONArray("trimRad")
            val travels = o.getJSONArray("travelDeg")
            val oks = o.getJSONArray("confirmed")
            // A joint confirmed on other wiring hasn't been confirmed on this one.
            val pins = o.optJSONArray("pins")
            val sameWiring = pins != null && pins.length() == n && (0 until n).all { pins.getInt(it) == defaults[it].printedPin }
            for (i in 0 until n) {
                direction[i] = if (dirs.getInt(i) < 0) -1 else 1
                trimRad[i] = trims.getDouble(i)
                travelDeg[i] = travels.getDouble(i)
                confirmed[i] = sameWiring && oks.getBoolean(i)
            }
            setupConfirmed = sameWiring && o.optBoolean("setupConfirmed", false)
            pinsStartAtOne = o.getBoolean("pinsStartAtOne")
            // A file from before this setting existed gets the new default. The trims in it still mean
            // what they meant, since a trim is an offset in servo space, not a joint angle.
            centerAtStand = o.optBoolean("centerAtStand", true)
            val saved = Mount(o.getInt("mountFront"), o.getInt("mountLeft"))
            if (saved.valid) mount = saved
            checks = SensorCheckState(
                flat = o.getBoolean("checkFlat"),
                noseDown = o.getBoolean("checkNose"),
                leftDown = o.getBoolean("checkLeft"),
                turnLeft = o.getBoolean("checkTurn"),
            )
            limpTested = o.getBoolean("limpTested")
        } catch (_: JSONException) {
        }
    }
}
