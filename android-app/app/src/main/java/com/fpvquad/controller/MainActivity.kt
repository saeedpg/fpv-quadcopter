package com.fpvquad.controller

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Bundle
import android.webkit.WebSettings
import android.webkit.WebView
import android.widget.Button
import android.widget.EditText
import android.widget.TextView
import android.widget.Toast
import android.widget.ToggleButton
import androidx.appcompat.app.AppCompatActivity
import java.net.HttpURLConnection
import java.net.URL
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.roundToInt
import kotlin.math.sqrt

class MainActivity : AppCompatActivity(), SensorEventListener {

    private data class CtrlPacket(val t: Int, val y: Int, val p: Int, val r: Int)

    private lateinit var joystickLeft: DualJoystickView
    private lateinit var joystickRight: DualJoystickView
    private lateinit var webStream: WebView
    private lateinit var etIp: EditText
    private lateinit var tvTelemetry: TextView
    private lateinit var btnStop: Button
    private lateinit var btnTilt: ToggleButton
    private lateinit var btnZeroTilt: Button
    private lateinit var btnConnectStream: Button

    private lateinit var sensorManager: SensorManager
    private var accelSensor: Sensor? = null

    @Volatile private var throttleVal = 0
    @Volatile private var yawVal = 0
    @Volatile private var pitchVal = 0
    @Volatile private var rollVal = 0
    @Volatile private var tiltEnabled = false

    @Volatile private var lastRawPitchDeg = 0f
    @Volatile private var lastRawRollDeg = 0f
    @Volatile private var pitchOffsetDeg = 0f
    @Volatile private var rollOffsetDeg = 0f

    private val maxTiltDeg = 28f
    private val deadzoneDeg = 4f
    private var lastSensorDispatchMs = 0L

    private val networkExecutor = Executors.newSingleThreadExecutor()
    private val isSending = AtomicBoolean(false)
    private val latestPending = AtomicReference<CtrlPacket?>(null)

    @SuppressLint("SetJavaScriptEnabled")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        joystickLeft = findViewById(R.id.joystickLeft)
        joystickRight = findViewById(R.id.joystickRight)
        webStream = findViewById(R.id.webStream)
        etIp = findViewById(R.id.etIp)
        tvTelemetry = findViewById(R.id.tvTelemetry)
        btnStop = findViewById(R.id.btnStop)
        btnTilt = findViewById(R.id.btnTilt)
        btnZeroTilt = findViewById(R.id.btnZeroTilt)
        btnConnectStream = findViewById(R.id.btnConnectStream)

        sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager
        accelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)

        setupWebView()

        joystickLeft.isThrottleStick = true
        joystickRight.isThrottleStick = false

        joystickLeft.onMoveListener = { xNorm, yNorm ->
            yawVal = (xNorm * 100f).roundToInt().coerceIn(-100, 100)
            throttleVal = (yNorm * 255f).roundToInt().coerceIn(0, 255)
            dispatchControl()
        }

        joystickRight.onMoveListener = { xNorm, yNorm ->
            if (!tiltEnabled) {
                rollVal = (xNorm * 100f).roundToInt().coerceIn(-100, 100)
                pitchVal = (yNorm * 100f).roundToInt().coerceIn(-100, 100)
                dispatchControl()
            }
        }

        btnTilt.setOnCheckedChangeListener { _, isChecked ->
            tiltEnabled = isChecked
            joystickRight.isEnabled = !isChecked
            joystickRight.alpha = if (isChecked) 0.45f else 1.0f
            if (!isChecked) {
                pitchOffsetDeg = 0f
                rollOffsetDeg = 0f
                pitchVal = 0
                rollVal = 0
                joystickRight.resetToIdle()
                dispatchControl()
            }
        }

        btnZeroTilt.setOnClickListener {
            pitchOffsetDeg = lastRawPitchDeg
            rollOffsetDeg = lastRawRollDeg
            pitchVal = 0
            rollVal = 0
            dispatchControl()
            Toast.makeText(this, "Tilt zero calibrated", Toast.LENGTH_SHORT).show()
        }

        btnStop.setOnClickListener {
            throttleVal = 0
            yawVal = 0
            pitchVal = 0
            rollVal = 0
            pitchOffsetDeg = 0f
            rollOffsetDeg = 0f
            btnTilt.isChecked = false
            joystickLeft.resetToIdle()
            joystickRight.resetToIdle()
            dispatchControl()
        }

        btnConnectStream.setOnClickListener {
            loadCameraStream()
        }

        loadCameraStream()
    }

    override fun onResume() {
        super.onResume()
        accelSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }
    }

    override fun onPause() {
        super.onPause()
        sensorManager.unregisterListener(this)
    }

    override fun onSensorChanged(event: SensorEvent?) {
        if (event == null || event.sensor.type != Sensor.TYPE_ACCELEROMETER) return

        val ax = event.values[0]
        val ay = event.values[1]
        val az = event.values[2]

        lastRawPitchDeg = Math.toDegrees(atan2(-ax.toDouble(), sqrt((ay * ay + az * az).toDouble()))).toFloat()
        lastRawRollDeg  = Math.toDegrees(atan2(ay.toDouble(), abs(az).toDouble())).toFloat()

        if (!tiltEnabled) return

        val now = System.currentTimeMillis()
        if (now - lastSensorDispatchMs < 50L) return
        lastSensorDispatchMs = now

        val calibratedPitchDeg = lastRawPitchDeg - pitchOffsetDeg
        val calibratedRollDeg  = lastRawRollDeg - rollOffsetDeg

        pitchVal = angleToCommand(calibratedPitchDeg)
        rollVal  = angleToCommand(calibratedRollDeg)
        dispatchControl()
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
    }

    private fun angleToCommand(deg: Float): Int {
        if (abs(deg) <= deadzoneDeg) return 0
        val sign = if (deg > 0f) 1f else -1f
        val effective = (abs(deg) - deadzoneDeg) / (maxTiltDeg - deadzoneDeg)
        return (sign * effective.coerceIn(0f, 1f) * 100f).roundToInt().coerceIn(-100, 100)
    }

    @SuppressLint("SetJavaScriptEnabled")
    private fun setupWebView() {
        webStream.settings.apply {
            javaScriptEnabled = true
            domStorageEnabled = true
            cacheMode = WebSettings.LOAD_NO_CACHE
            loadWithOverviewMode = true
            useWideViewPort = true
        }
    }

    private fun loadCameraStream() {
        val ip = etIp.text.toString().trim().ifEmpty { "192.168.4.1" }
        val html = """
            <html>
            <body style="margin:0;padding:0;background:#000;display:flex;align-items:center;justify-content:center;height:100vh;overflow:hidden;">
              <img src="http://$ip:81/stream" style="width:100%;height:100%;object-fit:contain;" />
            </body>
            </html>
        """.trimIndent()
        webStream.loadDataWithBaseURL("http://$ip:81/", html, "text/html", "UTF-8", null)
    }

    private fun dispatchControl() {
        val pkt = CtrlPacket(throttleVal, yawVal, pitchVal, rollVal)
        runOnUiThread {
            tvTelemetry.text = "T:${pkt.t} Y:${pkt.y} P:${pkt.p} R:${pkt.r}"
        }

        latestPending.set(pkt)
        if (!isSending.compareAndSet(false, true)) {
            return
        }

        networkExecutor.execute {
            try {
                while (true) {
                    val next = latestPending.getAndSet(null) ?: break
                    sendHttpGet(next)
                }
            } finally {
                isSending.set(false)
                if (latestPending.get() != null) {
                    dispatchControl()
                }
            }
        }
    }

    private fun sendHttpGet(pkt: CtrlPacket) {
        val ip = etIp.text.toString().trim().ifEmpty { "192.168.4.1" }
        val urlStr = "http://$ip/ctrl?t=${pkt.t}&y=${pkt.y}&p=${pkt.p}&r=${pkt.r}"
        var conn: HttpURLConnection? = null
        try {
            val url = URL(urlStr)
            conn = (url.openConnection() as HttpURLConnection).apply {
                requestMethod = "GET"
                connectTimeout = 250
                readTimeout = 250
            }
            conn.responseCode
        } catch (_: Exception) {
        } finally {
            conn?.disconnect()
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        networkExecutor.shutdownNow()
    }
}
