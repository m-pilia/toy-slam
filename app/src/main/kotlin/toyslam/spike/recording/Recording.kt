package toyslam.spike.recording

import android.content.ContentValues
import android.content.Context
import android.os.Environment
import android.provider.MediaStore
import android.util.Log
import toyslam.spike.Native
import java.io.File
import java.io.IOException
import java.io.OutputStream
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

private const val SUBDIRECTORY = "toy_slam"

/**
 * Output files under `Download/toy_slam/`, written with the plain file API
 * (allowed for apps on Android 11+). If that is refused, files go to app
 * storage first and are copied into Downloads through MediaStore.
 */
class Recording(private val context: Context) {
    private class Active(val file: File, val viaMediaStore: Boolean)

    private var active: Active? = null

    val isActive: Boolean get() = active != null
    var fileName: String? = null
        private set

    private val publicDirectory: File
        get() = File(Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS), SUBDIRECTORY)

    private val fallbackDirectory: File
        get() = File(context.getExternalFilesDir(null), SUBDIRECTORY)

    /** Returns null on success, else the error message. */
    fun start(meta: String): String? {
        if (active != null) {
            return "already recording"
        }
        val name = "${timestamp()}.rrd"
        val publicFile = File(publicDirectory, name)
        val error = if (canCreate(publicFile)) Native.startRecording(publicFile.path, meta) else "cannot create"
        if (error == null) {
            active = Active(publicFile, viaMediaStore = false)
        } else {
            Log.w(Native.TAG, "recording to ${publicFile.path} failed ($error), using app storage")
            val fallbackFile = File(fallbackDirectory, name)
            fallbackFile.parentFile?.mkdirs()
            Native.startRecording(fallbackFile.path, meta)?.let { return it }
            active = Active(fallbackFile, viaMediaStore = true)
        }
        fileName = name
        return null
    }

    /** Returns a summary for the UI. */
    fun stop(): String {
        val recording = active ?: return "not recording"
        active = null
        val summary = Native.stopRecording()
        val location = if (recording.viaMediaStore) {
            copyToDownloads(recording.file.name, "application/octet-stream") { output ->
                recording.file.inputStream().use { it.copyTo(output) }
            }.also { recording.file.delete() }
        } else {
            recording.file.path
        }
        return "${recording.file.name}: $summary ($location)"
    }

    /**
     * Creates `Download/toy_slam/<name>` with [write], which returns null on
     * success, else the error. Returns where the file went, or the error.
     */
    fun writePublicFile(name: String, mimeType: String, write: (File) -> String?): String {
        val publicFile = File(publicDirectory, name)
        val error = if (canCreate(publicFile)) write(publicFile) else "cannot create"
        if (error == null) {
            return publicFile.path
        }
        publicFile.delete()
        Log.w(Native.TAG, "writing ${publicFile.path} failed ($error), using app storage")
        val fallbackFile = File(fallbackDirectory, name)
        fallbackFile.parentFile?.mkdirs()
        write(fallbackFile)?.let { return "failed: $it" }
        return copyToDownloads(name, mimeType) { output ->
            fallbackFile.inputStream().use { it.copyTo(output) }
        }.also { fallbackFile.delete() }
    }

    private fun canCreate(file: File): Boolean =
        try {
            file.parentFile?.mkdirs()
            file.createNewFile()
        } catch (e: IOException) {
            Log.w(Native.TAG, "cannot create ${file.path}: $e")
            false
        }

    private fun copyToDownloads(name: String, mimeType: String, write: (OutputStream) -> Unit): String {
        val values = ContentValues().apply {
            put(MediaStore.Downloads.DISPLAY_NAME, name)
            put(MediaStore.Downloads.MIME_TYPE, mimeType)
            put(MediaStore.Downloads.RELATIVE_PATH, "${Environment.DIRECTORY_DOWNLOADS}/$SUBDIRECTORY")
        }
        val resolver = context.contentResolver
        return try {
            val uri = resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
                ?: return "MediaStore insert failed"
            resolver.openOutputStream(uri)?.use(write) ?: return "MediaStore open failed"
            "MediaStore $uri"
        } catch (e: Exception) {
            "MediaStore copy failed: $e"
        }
    }

    companion object {
        fun timestamp(): String = SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.ROOT).format(Date())
    }
}
