package com.example.rlhexapod

import com.example.rlhexapod.robot.Motion
import com.example.rlhexapod.robot.RobotConfig
import java.io.File

/** The real exported package. Unit tests run from app/. */
object Fixtures {
    private val folder = File("../robot_package")
    val configJson by lazy { File(folder, "robot_config.json").readText() }
    val config by lazy { RobotConfig.parse(configJson) }
    val motion by lazy { Motion.parse(File(folder, "motion.json").readText()) }
    val goldenJson by lazy { File(folder, "golden_test.json").readText() }
}
