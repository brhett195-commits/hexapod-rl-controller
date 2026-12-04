package com.example.rlhexapod.web

import android.util.Log
import com.example.rlhexapod.control.Supervisor
import com.example.rlhexapod.control.UiCommand
import fi.iki.elonen.NanoHTTPD
import fi.iki.elonen.NanoWSD
import org.json.JSONException
import org.json.JSONObject
import java.io.IOException
import java.util.concurrent.CopyOnWriteArraySet
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/** One page and one WebSocket on the phone. It never touches the servos itself: it only posts to the supervisor. */
class WebServer(
    port: Int,
    private val page: String,
    private val supervisor: Supervisor,
    private val batteryPercent: () -> Int,
) : NanoWSD(port) {
    private val sockets = CopyOnWriteArraySet<PageSocket>()
    private val publisher = Executors.newSingleThreadScheduledExecutor { r ->
        Thread(r, "web-status").apply { isDaemon = true }
    }

    fun startServing() {
        start(0, true) // no read timeout: a throttled background tab is still a page
        publisher.scheduleWithFixedDelay(::publish, 0, STATUS_MS, TimeUnit.MILLISECONDS)
    }

    fun stopServing() {
        publisher.shutdownNow()
        stop()
    }

    override fun serve(session: IHTTPSession): Response {
        // A web page from anywhere else could otherwise open this socket through the laptop's browser and drive the robot.
        if (isWebsocketRequested(session) && !sameOrigin(session)) {
            return newFixedLengthResponse(Response.Status.FORBIDDEN, MIME_PLAINTEXT, "Wrong origin")
        }
        return super.serve(session)
    }

    private fun sameOrigin(session: IHTTPSession): Boolean {
        val origin = session.headers["origin"] ?: return true
        return origin.substringAfter("://") == session.headers["host"]
    }

    override fun serveHttp(session: IHTTPSession): Response {
        if (session.uri != "/" && session.uri != "/index.html") {
            return newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "Not found")
        }
        return newFixedLengthResponse(Response.Status.OK, "text/html; charset=utf-8", page).apply {
            addHeader("Cache-Control", "no-store")
        }
    }

    override fun openWebSocket(handshake: IHTTPSession): WebSocket = PageSocket(handshake)

    private fun publish() {
        try {
            val status = supervisor.status ?: return
            if (sockets.isEmpty()) return
            val json = StatusJson.build(status, batteryPercent())
            for (socket in sockets) {
                try {
                    socket.send(json)
                } catch (_: IOException) {
                    sockets.remove(socket)
                }
            }
        } catch (t: Throwable) {
            // scheduleWithFixedDelay stops for good after a throw, and the readout must keep going.
            Log.e("WebServer", "publish failed", t)
        }
    }

    private fun onMessage(client: Any, text: String) {
        val m = try {
            JSONObject(text)
        } catch (_: JSONException) {
            return
        }
        val now = System.nanoTime()
        supervisor.keys.heard(now)
        val command = when (m.optString("t")) {
            "keys" -> {
                supervisor.keys.onKeys(client, m.optString("k"), now)
                return
            }
            "stop" -> UiCommand.Stop("STOP was pressed")
            "dry" -> UiCommand.DryRun
            "jog_start" -> UiCommand.JogStart
            "jog_select" -> UiCommand.JogSelect(m.optInt("joint", -1))
            "jog_step" -> UiCommand.JogStep(m.optDouble("deg", 0.0))
            "jog_center" -> UiCommand.JogCenter
            "jog_reverse" -> UiCommand.JogReverse
            "jog_trim" -> UiCommand.JogTrim(m.optDouble("deg", 0.0))
            "jog_travel" -> UiCommand.JogTravel(m.optDouble("deg", 0.0), m.optBoolean("all"))
            "jog_set_center" -> UiCommand.JogSetCenter
            "jog_stand_pose" -> UiCommand.JogStandPose
            "mirror_side" -> UiCommand.MirrorSide(m.optBoolean("left"))
            "center_at_stand" -> UiCommand.CenterAtStand(m.optBoolean("value"))
            "jog_confirm" -> UiCommand.JogConfirm(m.optBoolean("ok"))
            "setup_confirmed" -> UiCommand.SetupConfirmed(m.optBoolean("ok"))
            "pins" -> UiCommand.PinsStartAtOne(m.optBoolean("startAtOne", true))
            "center_all" -> UiCommand.CenterAll
            "stand" -> UiCommand.Stand
            "stand_continue" -> UiCommand.StandContinue
            "walk" -> UiCommand.Walk
            "mount" -> UiCommand.SetMount(m.optInt("front"), m.optInt("left"))
            "gyro_bias" -> UiCommand.RecalibrateGyro
            "checks_reset" -> UiCommand.ResetSensorChecks
            "limp_tested" -> UiCommand.LimpTested(m.optBoolean("ok"))
            else -> return
        }
        supervisor.post(command)
    }

    private inner class PageSocket(handshake: IHTTPSession) : WebSocket(handshake) {
        override fun onOpen() {
            sockets.add(this)
        }

        override fun onClose(code: WebSocketFrame.CloseCode?, reason: String?, initiatedByRemote: Boolean) {
            sockets.remove(this)
        }

        override fun onMessage(message: WebSocketFrame) {
            onMessage(this, message.textPayload)
        }

        override fun onPong(pong: WebSocketFrame?) = Unit

        override fun onException(exception: IOException?) {
            sockets.remove(this)
        }
    }

    private companion object {
        const val STATUS_MS = 100L
    }
}
