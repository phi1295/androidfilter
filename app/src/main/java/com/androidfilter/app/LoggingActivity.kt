package com.androidfilter.app

import android.os.Bundle
import android.widget.Button
import android.widget.CheckBox
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Testing screen for capturing raw sensor and fused-filter data to CSV for
 * offline analysis: pick which streams to record, then start and stop
 * recording. Each session writes one CSV per stream into its own timestamped
 * directory under the app's external files dir, so a session can be pulled
 * off the device with `adb pull` (or a file manager) and loaded directly
 * into pandas, R, or a spreadsheet.
 *
 * Talks to [NativeEngine] directly rather than through
 * [DeadReckoningService]'s AIDL interface. Logging is a debugging facility
 * for this app, not part of the cross-process API other apps consume, and
 * these screens share the service's process anyway -- so routing it through
 * AIDL would enlarge the published contract for no benefit. It does mean
 * the filter has to be running (Start Tracking on the main screen) before a
 * session can begin, since the engine that owns the sensor stream is what
 * does the recording.
 */
class LoggingActivity : AppCompatActivity() {

    private lateinit var streamContainer: LinearLayout
    private lateinit var statusText: TextView
    private lateinit var toggleButton: Button

    private val checkBoxes = mutableMapOf<NativeEngine.LogStream, CheckBox>()
    private var activeSessionDirectory: File? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_logging)

        streamContainer = findViewById(R.id.streamContainer)
        statusText = findViewById(R.id.loggingStatusText)
        toggleButton = findViewById(R.id.loggingToggleButton)

        buildStreamCheckBoxes()
        toggleButton.setOnClickListener { toggleLogging() }
    }

    override fun onResume() {
        super.onResume()
        // The session may have been stopped elsewhere (e.g. the service was
        // stopped), so re-read the real state rather than trusting our own.
        renderState()
    }

    /**
     * Builds one checkbox per [NativeEngine.LogStream] from the enum itself,
     * so adding a stream on the native side surfaces here automatically
     * rather than needing a matching hand-written view.
     */
    private fun buildStreamCheckBoxes() {
        val savedMask = LoggingPreferences.streamMask(this)
        for (stream in NativeEngine.LogStream.values()) {
            val checkBox = CheckBox(this).apply {
                text = getString(labelResource(stream))
                isChecked = (savedMask and stream.bit) != 0
                setOnCheckedChangeListener { _, _ -> persistStreamMask() }
            }
            checkBoxes[stream] = checkBox
            streamContainer.addView(checkBox)
        }
    }

    private fun labelResource(stream: NativeEngine.LogStream): Int = when (stream) {
        NativeEngine.LogStream.ACCELEROMETER -> R.string.stream_accelerometer
        NativeEngine.LogStream.GYROSCOPE -> R.string.stream_gyroscope
        NativeEngine.LogStream.MAGNETOMETER -> R.string.stream_magnetometer
        NativeEngine.LogStream.ROTATION_VECTOR -> R.string.stream_rotation_vector
        NativeEngine.LogStream.PRESSURE -> R.string.stream_pressure
        NativeEngine.LogStream.STEP_DETECTOR -> R.string.stream_step_detector
        NativeEngine.LogStream.GPS_FIX -> R.string.stream_gps_fix
        NativeEngine.LogStream.FILTER_STATE -> R.string.stream_filter_state
    }

    private fun selectedStreamMask(): Int =
        checkBoxes.entries.fold(0) { mask, (stream, checkBox) ->
            if (checkBox.isChecked) mask or stream.bit else mask
        }

    private fun persistStreamMask() {
        LoggingPreferences.setStreamMask(this, selectedStreamMask())
    }

    private fun toggleLogging() {
        if (NativeEngine.nativeIsLoggingActive()) {
            NativeEngine.nativeStopLogging()
            renderState()
            return
        }

        val mask = selectedStreamMask()
        if (mask == 0) {
            Toast.makeText(this, R.string.logging_no_streams_selected, Toast.LENGTH_LONG).show()
            return
        }

        val sessionDirectory = newSessionDirectory()
        if (!NativeEngine.nativeStartLogging(sessionDirectory.absolutePath, mask)) {
            // Most likely cause by far: the filter isn't running, so there's
            // no engine to record from. Say so rather than reporting a bare
            // failure the user can't act on.
            Toast.makeText(this, R.string.logging_start_failed, Toast.LENGTH_LONG).show()
            return
        }
        activeSessionDirectory = sessionDirectory
        renderState()
    }

    /**
     * A fresh timestamped directory per session, under the app's external
     * files dir so it's reachable over adb/MTP without any storage
     * permission (getExternalFilesDir is app-scoped).
     */
    private fun newSessionDirectory(): File {
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        return File(File(getExternalFilesDir(null), "logs"), "session_$stamp").apply { mkdirs() }
    }

    private fun renderState() {
        val active = NativeEngine.nativeIsLoggingActive()
        toggleButton.setText(if (active) R.string.stop_logging else R.string.start_logging)
        // Selection is baked into a session at start, so let it read as
        // fixed for the duration rather than implying a live change.
        checkBoxes.values.forEach { it.isEnabled = !active }

        statusText.text = if (active) {
            getString(R.string.logging_active_format, activeSessionDirectory?.absolutePath ?: "")
        } else {
            getString(R.string.logging_idle)
        }
    }
}
