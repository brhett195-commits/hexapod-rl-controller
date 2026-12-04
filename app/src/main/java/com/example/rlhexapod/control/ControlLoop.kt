package com.example.rlhexapod.control

import android.os.Process
import android.util.Log
import java.util.concurrent.locks.LockSupport
import kotlin.math.roundToLong

/** Runs the supervisor at exactly control_hz on its own thread, on a grid from a monotonic clock so it doesn't drift. */
class ControlLoop(private val supervisor: Supervisor, hz: Double) {
    private val periodNs = (1e9 / hz).roundToLong()
    @Volatile private var running = false
    private var thread: Thread? = null

    fun start() {
        running = true
        thread = Thread(::run, "control-loop").also { it.start() }
    }

    fun stop() {
        running = false
        thread?.join(1000)
        supervisor.shutdown()
    }

    private fun run() {
        Process.setThreadPriority(Process.THREAD_PRIORITY_URGENT_AUDIO)
        var next = System.nanoTime() + periodNs
        while (running) {
            var wait = next - System.nanoTime()
            while (wait > 0) {
                LockSupport.parkNanos(wait)
                wait = next - System.nanoTime()
            }
            val start = System.nanoTime()
            try {
                supervisor.tick(start)
            } catch (t: Throwable) {
                // tick handles its own failures. If it ever doesn't, stop sending and the Maestro's Timeout lets go.
                Log.e("ControlLoop", "tick failed", t)
                running = false
            }
            val end = System.nanoTime()
            next += periodNs
            // Far behind: skip the missed slots rather than rush through them, since the gait's clock assumes 20 ms a tick.
            val missed = if (end - next >= periodNs) (end - next) / periodNs else 0L
            next += missed * periodNs
            supervisor.stats.record(start, end, missed)
        }
    }
}
