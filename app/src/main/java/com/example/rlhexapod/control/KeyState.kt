package com.example.rlhexapod.control

import com.example.rlhexapod.robot.RobotConfig

/**
 * The keys the page says are held, and the dead-man: nothing for 300 ms means no command. Web threads
 * write, the control thread reads. A key held by one page isn't cleared by another page's idle
 * re-sends, so a second open tab can't fight the one driving.
 */
class KeyState(private val cfg: RobotConfig) {
    private class Held(val keys: String, val atNs: Long, val client: Any?)

    @Volatile private var held = Held("", 0L, null)

    /** The last time any page was heard from. */
    @Volatile var lastHeardNs = 0L
        private set

    fun heard(nowNs: Long) {
        lastHeardNs = nowNs
    }

    @Synchronized
    fun onKeys(client: Any, keys: String, nowNs: Long) {
        val current = held
        if (keys.isNotEmpty() || current.client === client || current.keys.isEmpty()) {
            held = Held(keys.uppercase().toSet().filter { it in cfg.keys }.joinToString(""), nowNs, client)
        }
    }

    @Synchronized
    fun clear(nowNs: Long) {
        held = Held("", nowNs, null)
    }

    /** The keys in force, after the dead-man. */
    fun activeKeys(nowNs: Long): String {
        val current = held
        return if (nowNs - current.atNs > DEAD_MAN_NS) "" else current.keys
    }

    /** Keys add together. */
    fun command(keys: String, into: DoubleArray) {
        into.fill(0.0)
        for (k in keys) {
            val v = cfg.keys[k] ?: continue
            for (i in 0 until 3) into[i] += v[i]
        }
    }

    companion object {
        const val DEAD_MAN_NS = 300_000_000L
    }
}
