package com.example.rlhexapod

import android.Manifest
import android.content.Intent
import android.os.Build
import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import com.example.rlhexapod.control.Mode
import com.example.rlhexapod.control.Status
import com.example.rlhexapod.control.UiCommand
import com.example.rlhexapod.ui.theme.RLHexapodTheme
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext
import java.net.Inet4Address
import java.net.NetworkInterface

/** The phone only shows the state and a STOP. The robot is driven from the page on the laptop. */
class MainActivity : ComponentActivity() {
    private val askNotifications = registerForActivityResult(ActivityResultContracts.RequestPermission()) {}

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            askNotifications.launch(Manifest.permission.POST_NOTIFICATIONS)
        }
        ContextCompat.startForegroundService(this, Intent(this, RobotService::class.java))
        setContent {
            RLHexapodTheme {
                Scaffold(modifier = Modifier.fillMaxSize()) { innerPadding ->
                    RobotScreen(
                        onStop = { RobotService.instance?.supervisor?.post(UiCommand.Stop("STOP was pressed on the phone")) },
                        onQuit = {
                            stopService(Intent(this, RobotService::class.java))
                            finishAndRemoveTask()
                        },
                        modifier = Modifier.padding(innerPadding),
                    )
                }
            }
        }
    }

    // The Maestro was plugged in while the app was open.
    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        RobotService.instance?.scanUsb()
    }
}

@Composable
fun RobotScreen(onStop: () -> Unit, onQuit: () -> Unit, modifier: Modifier = Modifier) {
    var status by remember { mutableStateOf<Status?>(null) }
    var startError by remember { mutableStateOf<String?>(null) }
    var addresses by remember { mutableStateOf(emptyList<String>()) }
    LaunchedEffect(Unit) {
        while (true) {
            val service = RobotService.instance
            status = service?.supervisor?.status
            startError = service?.startError
            delay(250)
        }
    }
    LaunchedEffect(Unit) {
        while (true) {
            addresses = withContext(Dispatchers.IO) { wifiAddresses() }
            delay(5000)
        }
    }
    Column(
        modifier = modifier
            .fillMaxSize()
            .padding(16.dp)
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Text(stringResource(R.string.app_name), style = MaterialTheme.typography.headlineSmall)
        startError?.let { Text("Couldn't start: $it", color = MaterialTheme.colorScheme.error) }

        val s = status
        Text(
            modeText(s?.mode),
            fontSize = 28.sp,
            fontWeight = FontWeight.Bold,
        )
        if (!s?.reason.isNullOrEmpty()) Text(s.reason)
        if (s != null) {
            Text("Maestro: ${s.maestroStatus}")
            val golden = s.golden
            Text(
                "Golden test: " + when {
                    golden == null && s.goldenError.isNotEmpty() -> "couldn't run"
                    golden == null -> "running…"
                    golden.ok -> "passed"
                    else -> "FAILED: nothing will be sent to a servo"
                },
            )
            Text("Loop: %.1f Hz, worst tick %.1f ms".format(s.loopHz, s.worstTickMs))
        }

        Button(
            onClick = onStop,
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828), contentColor = Color.White),
            modifier = Modifier
                .fillMaxWidth()
                .height(96.dp),
        ) {
            Text("STOP", fontSize = 32.sp, fontWeight = FontWeight.Bold)
        }

        Text("Drive it from a laptop", fontWeight = FontWeight.Bold)
        Text("adb forward tcp:${RobotService.PORT} tcp:${RobotService.PORT}, then http://localhost:${RobotService.PORT}")
        addresses.forEach { Text("or http://$it:${RobotService.PORT}") }

        OutlinedButton(onClick = onQuit, modifier = Modifier.fillMaxWidth()) {
            Text("Quit")
        }
    }
}

private fun modeText(mode: Mode?) = when (mode) {
    null -> "Starting…"
    Mode.DRY_RUN -> "Dry run"
    Mode.JOG -> "Servo jog"
    Mode.CENTER_RAMP -> "Going to center"
    Mode.CENTER -> "Holding center"
    Mode.STAND_PLACE -> "Place the legs"
    Mode.STAND_RAMP -> "Going to stand"
    Mode.STAND -> "Standing"
    Mode.WALK -> "Walking"
    Mode.STOP_HOLD -> "Stopped: holding"
    Mode.LIMP -> "Limp"
}

private fun wifiAddresses(): List<String> = try {
    NetworkInterface.getNetworkInterfaces().toList()
        .filter { it.isUp && !it.isLoopback }
        .flatMap { it.inetAddresses.toList() }
        .filterIsInstance<Inet4Address>()
        .map { it.hostAddress ?: "" }
        .filter { it.isNotEmpty() }
} catch (_: Exception) {
    emptyList()
}
