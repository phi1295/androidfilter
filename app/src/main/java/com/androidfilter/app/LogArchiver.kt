package com.androidfilter.app

import java.io.BufferedInputStream
import java.io.File
import java.io.FileInputStream
import java.io.FileOutputStream
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

/**
 * Zips a logging session directory into a single file for sharing. A session
 * is a handful of CSVs under the app's external files dir
 * (`Android/data/com.androidfilter.app/files/logs/session_.../`), which
 * scoped storage hides from ordinary file manager apps on Android 11+ even
 * though the files are genuinely there -- see [LoggingActivity]'s share
 * button, which hands the result to Android's share sheet instead of relying
 * on the user being able to browse to it.
 */
object LogArchiver {
    /** Zips every regular file directly inside [sourceDirectory] into [destinationZip]. */
    fun zipDirectory(sourceDirectory: File, destinationZip: File) {
        val files = sourceDirectory.listFiles()?.filter { it.isFile } ?: emptyList()
        ZipOutputStream(FileOutputStream(destinationZip)).use { zipOut ->
            for (file in files) {
                zipOut.putNextEntry(ZipEntry(file.name))
                BufferedInputStream(FileInputStream(file)).use { it.copyTo(zipOut) }
                zipOut.closeEntry()
            }
        }
    }
}
