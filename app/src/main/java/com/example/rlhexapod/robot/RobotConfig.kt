package com.example.rlhexapod.robot

import org.json.JSONArray
import org.json.JSONObject

data class Joint(
    val id: String,
    val label: String,
    val index: Int,
    val printedPin: Int,
    val standRad: Double,
    val minRad: Double,
    val maxRad: Double,
    val maxSpeedRadS: Double,
    val travelDeg: Double,
    val pulseMinUs: Double,
    val pulseMaxUs: Double,
    val centerRad: Double,
    val direction: Int,
    val trimRad: Double,
)

/** robot_config.json. Joints are always in `index` order, the order the policy uses. */
class RobotConfig(
    /** What the export says it is: the robot's name, the training session and the checkpoint inside it. */
    val policyName: String,
    val session: String,
    val policyFile: String,
    val controlHz: Double,
    val actionScale: Double,
    val obsSize: Int,
    val actionSize: Int,
    val historyFrames: Int,
    val historyEvery: Int,
    val historyKeep: Int,
    val holdStillWithNoCommand: Boolean,
    val tiltStopDeg: Double,
    val keys: Map<Char, DoubleArray>,
    val pinsStartAtOne: Boolean,
    val joints: List<Joint>,
) {
    companion object {
        fun parse(json: String): RobotConfig {
            val root = JSONObject(json)
            val history = root.getJSONObject("imu_history")
            val keys = root.getJSONObject("keys")
            val joints = root.getJSONArray("joints")
            return RobotConfig(
                policyName = root.optString("robot"),
                session = root.optString("session"),
                policyFile = root.optString("policy_file"),
                controlHz = root.getDouble("control_hz"),
                actionScale = root.getDouble("action_scale"),
                obsSize = root.getInt("obs_size"),
                actionSize = root.getInt("action_size"),
                historyFrames = history.getInt("frames"),
                historyEvery = history.getInt("every"),
                historyKeep = history.getInt("keep"),
                holdStillWithNoCommand = root.getBoolean("hold_still_with_no_command"),
                tiltStopDeg = root.getDouble("tilt_stop_deg"),
                keys = keys.keys().asSequence().associate { name ->
                    val key = keys.getJSONObject(name)
                    name[0] to doubleArrayOf(
                        key.optDouble("forward_m_s", 0.0),
                        key.optDouble("left_m_s", 0.0),
                        key.optDouble("turn_left_rad_s", 0.0),
                    )
                },
                pinsStartAtOne = root.getBoolean("pins_start_at_one"),
                joints = List(joints.length()) { parseJoint(joints.getJSONObject(it)) }.sortedBy { it.index },
            )
        }

        private fun parseJoint(j: JSONObject) = Joint(
            id = j.getString("id"),
            label = j.getString("label"),
            index = j.getInt("index"),
            printedPin = j.getInt("printed_pin"),
            standRad = j.getDouble("stand_rad"),
            minRad = j.getDouble("min_rad"),
            maxRad = j.getDouble("max_rad"),
            maxSpeedRadS = j.getDouble("max_speed_rad_s"),
            travelDeg = j.getDouble("travel_deg"),
            pulseMinUs = j.getDouble("pulse_min_us"),
            pulseMaxUs = j.getDouble("pulse_max_us"),
            centerRad = j.getDouble("center_rad"),
            direction = j.getInt("direction"),
            trimRad = j.getDouble("trim_rad"),
        )
    }
}

/** motion.json: the walking motion the policy corrects. */
class Motion(
    val cyclesPerS: Double,
    val baseRad: DoubleArray,
    val blendSpeeds: Map<String, Double>,
    val directions: Map<String, Array<DoubleArray>>,
) {
    companion object {
        fun parse(json: String): Motion {
            val root = JSONObject(json)
            val speeds = root.getJSONObject("blend_speeds")
            val directions = root.getJSONObject("directions")
            return Motion(
                cyclesPerS = root.getDouble("cycles_per_s"),
                baseRad = root.getJSONArray("base_rad").toDoubles(),
                blendSpeeds = speeds.keys().asSequence().associateWith { speeds.getDouble(it) },
                directions = directions.keys().asSequence().associateWith { name ->
                    val table = directions.getJSONArray(name)
                    Array(table.length()) { table.getJSONArray(it).toDoubles() }
                },
            )
        }
    }
}

internal fun JSONArray.toDoubles() = DoubleArray(length()) { getDouble(it) }
