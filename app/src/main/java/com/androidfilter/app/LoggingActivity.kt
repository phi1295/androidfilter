package com.androidfilter.app

import android.content.Intent
import android.os.Bundle
import android.widget.Button
import android.widget.CheckBox
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.FileProvider
import java.io.File
import java.io.IOException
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
    private lateinit var shareButton: Button

    private val checkBoxes = mutableMapOf<NativeEngine.LogStream, CheckBox>()
    private var activeSessionDirectory: File? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_logging)

        streamContainer = findViewById(R.id.streamContainer)
        statusText = findViewById(R.id.loggingStatusText)
        toggleButton = findViewById(R.id.loggingToggleButton)
        shareButton = findViewById(R.id.shareLogsButton)

        buildStreamCheckBoxes()
        toggleButton.setOnClickListener { toggleLogging() }
        shareButton.setOnClickListener { shareLastSession() }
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
            // Stop (which flushes and closes the CSVs) before the directory
            // is eligible to share -- sharing a still-open session would zip
            // whatever happened to be flushed, not the complete files.
            NativeEngine.nativeStopLogging()
            activeSessionDirectory = null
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

    private fun logsRootDirectory(): File = File(getExternalFilesDir(null), "logs")

    /**
     * A fresh timestamped directory per session, under the app's external
     * files dir so it's reachable over adb/MTP without any storage
     * permission (getExternalFilesDir is app-scoped).
     */
    private fun newSessionDirectory(): File {
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        return File(logsRootDirectory(), "session_$stamp").apply { mkdirs() }
    }

    /**
     * The most recently created session directory, found by scanning rather
     * than by remembering it in memory -- sharing should work even if this
     * activity was recreated (rotation, or reopened after the process died)
     * between recording a session and sharing it.
     */
    private fun mostRecentSessionDirectory(): File? =
        logsRootDirectory().listFiles { file -> file.isDirectory }
            ?.maxByOrNull { it.lastModified() }

    /**
     * Zips the most recent completed session and hands it to Android's share
     * sheet. This exists specifically because sessions live under
     * Android/data/<pkg>/files, which scoped storage hides from ordinary file
     * manager apps on Android 11+ -- the files are real, but not reachable by
     * browsing, only by adb or by an app-mediated path like this one.
     */
    private fun shareLastSession() {
        val session = mostRecentSessionDirectory()
        val files = session?.listFiles { file -> file.isFile }
        if (session == null || files.isNullOrEmpty()) {
            Toast.makeText(this, R.string.logging_no_session_to_share, Toast.LENGTH_LONG).show()
            return
        }

        // A recorded-but-empty step stream means PDR and stride calibration
        // never ran, which invalidates any conclusion drawn from the session
        // about them. Say so at share time rather than letting it be
        // discovered later during analysis.
        val stepFile = files.firstOrNull { it.name == "step_detector.csv" }
        if (stepFile != null && stepFile.readLines().size <= 1) {
            Toast.makeText(this, R.string.logging_step_detector_empty, Toast.LENGTH_LONG).show()
        }

        val exportsDir = File(cacheDir, "log_exports").apply { mkdirs() }
        val zipFile = File(exportsDir, "${session.name}.zip")
        try {
            LogArchiver.zipDirectory(session, zipFile)
        } catch (e: IOException) {
            Toast.makeText(this, R.string.logging_export_failed, Toast.LENGTH_LONG).show()
            return
        }

        val uri = FileProvider.getUriForFile(this, "$packageName.fileprovider", zipFile)
        val sendIntent = Intent(Intent.ACTION_SEND).apply {
            type = "application/zip"
            putExtra(Intent.EXTRA_STREAM, uri)
            addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        }
        startActivity(Intent.createChooser(sendIntent, getString(R.string.logging_share_chooser_title)))
    }

    /**
     * Names the session that "Share Last Session" would actually send, and
     * how old it is. Without this the button silently shares whatever the
     * newest directory happens to be -- which, if a new recording was never
     * started, is the *previous* session. That has already caused a stale
     * capture to be analyzed as though it were fresh, so the age is stated up
     * front rather than left to be discovered by comparing checksums.
     */
    private fun shareTargetSummary(): String {
        val session = mostRecentSessionDirectory() ?: return getString(R.string.logging_no_session_yet)
        val files = session.listFiles { f -> f.isFile }?.size ?: 0
        val ageMinutes = (System.currentTimeMillis() - session.lastModified()) / 60_000
        return getString(R.string.logging_share_target_format, session.name, files, ageMinutes)
    }

    private fun renderState() {
        val active = NativeEngine.nativeIsLoggingActive()
        toggleButton.setText(if (active) R.string.stop_logging else R.string.start_logging)
        // Selection is baked into a session at start, so let it read as
        // fixed for the duration rather than implying a live change.
        checkBoxes.values.forEach { it.isEnabled = !active }
        // Disabled while recording: the most-recent session would be the one
        // still being written, and zipping it mid-write would share
        // incomplete files rather than the finished session.
        shareButton.isEnabled = !active

        statusText.text = if (active) {
            getString(R.string.logging_active_format, activeSessionDirectory?.absolutePath ?: "")
        } else {
            getString(R.string.logging_idle) + "\n\n" + shareTargetSummary()
        }
    }
}
