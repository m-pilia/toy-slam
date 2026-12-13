package toyslam.slam.recording

import android.content.ContentValues
import android.content.Context
import android.os.Environment
import android.provider.MediaStore
import android.util.Log
import toyslam.slam.Native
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
 * storage; single files are then copied into Downloads through MediaStore.
 */
class Recording(private val context: Context) {
    /** A file being written, and whether it still has to go to Downloads. */
    class Target(val file: File, val viaMediaStore: Boolean)

    private val publicDirectory: File
        get() = File(Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS), SUBDIRECTORY)

    private val fallbackDirectory: File
        get() = File(context.getExternalFilesDir(null), SUBDIRECTORY)

    fun rrdTarget(timestamp: String): Target {
        val name = "$timestamp.rrd"
        val publicFile = File(publicDirectory, name)
        if (canCreate(publicFile)) {
            return Target(publicFile, viaMediaStore = false)
        }
        val fallbackFile = File(fallbackDirectory, name)
        fallbackFile.parentFile?.mkdirs()
        return Target(fallbackFile, viaMediaStore = true)
    }

    /** Copies a fallback file into Downloads; returns where the file is. */
    fun finish(target: Target): String {
        if (!target.viaMediaStore) {
            return target.file.path
        }
        return copyToDownloads(target.file.name, "application/octet-stream") { output ->
            target.file.inputStream().use { it.copyTo(output) }
        }.also { target.file.delete() }
    }

    /**
     * `Download/toy_slam/sessions/<timestamp>/`, or the app's external files
     * directory if Downloads is refused (pull it with adb from there).
     */
    fun sessionDirectory(timestamp: String): File {
        val publicDir = File(publicDirectory, "sessions/$timestamp")
        if (publicDir.mkdirs() && File(publicDir, ".probe").let { canCreate(it) && it.delete() }) {
            return publicDir
        }
        publicDir.delete()
        return File(fallbackDirectory, "sessions/$timestamp").also { it.mkdirs() }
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
