package org.opensurroundview.osv_cockpit

import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaFormat
import android.media.MediaMuxer
import android.media.MediaPlayer
import android.os.SystemClock
import android.util.Log
import android.view.Surface
import java.io.File

// All operations are serialized by the render Handler. Only complete, sealed
// files are listed. The encoder input is a separate surface without HMI layers.
internal class Dashcam(
    private val directory: File,
    private val encode: (Surface?, Long) -> Boolean,
    private val publish: (Int, Float, Float, Boolean, Int) -> Unit,
) {
    private var codec: MediaCodec? = null
    private var muxer: MediaMuxer? = null
    private var input: Surface? = null
    private var partial: File? = null
    private var track = -1
    private var first = 0L
    private var last = -1L
    private var samples = 0
    private var player: MediaPlayer? = null
    private var current = -1
    private var previous = -1f
    private var completed = false
    private var requested = -1f
    private var clips = listOf<File>()
    private val info = MediaCodec.BufferInfo()

    private fun refresh() {
        directory.mkdirs()
        val pattern = Regex("osv-[0-9]+\\.mp4")
        clips = directory.listFiles()?.filter { it.isFile && pattern.matches(it.name) }
            ?.sortedByDescending { it.name }.orEmpty()
    }

    fun resume() {
        refresh()
        publish(clips.size, 0f, 0f, false, 0)
    }

    private fun start(now: Long) {
        refresh()
        var bytes = clips.sumOf { it.length() }
        for (file in clips.asReversed()) {
            if (bytes < 970_000_000L && directory.usableSpace >= 80_000_000L) break
            val length = file.length()
            check(file.delete())
            bytes -= length
        }
        check(directory.usableSpace >= 80_000_000L)
        refresh()
        val temporary = File(directory, "osv-${System.currentTimeMillis()}.partial")
        partial = temporary
        val format = MediaFormat.createVideoFormat("video/avc", 1280, 720).apply {
            setInteger(MediaFormat.KEY_COLOR_FORMAT, MediaCodecInfo.CodecCapabilities.COLOR_FormatSurface)
            setInteger(MediaFormat.KEY_BIT_RATE, 5_000_000)
            setInteger(MediaFormat.KEY_FRAME_RATE, 30)
            setInteger(MediaFormat.KEY_I_FRAME_INTERVAL, 1)
        }
        val encoder = MediaCodec.createEncoderByType("video/avc")
        codec = encoder
        encoder.configure(format, null, null, MediaCodec.CONFIGURE_FLAG_ENCODE)
        input = encoder.createInputSurface()
        muxer = MediaMuxer(temporary.absolutePath, MediaMuxer.OutputFormat.MUXER_OUTPUT_MPEG_4)
        encoder.start()
        track = -1
        samples = 0
        first = now
        last = -1L
    }

    private fun drain(finish: Boolean) {
        val encoder = checkNotNull(codec)
        val file = checkNotNull(muxer)
        if (finish) encoder.signalEndOfInputStream()
        val deadline = SystemClock.elapsedRealtime() + 1500
        while (SystemClock.elapsedRealtime() < deadline) {
            val index = encoder.dequeueOutputBuffer(info, if (finish) 10_000L else 0L)
            when {
                index == MediaCodec.INFO_TRY_AGAIN_LATER -> if (!finish) return
                index == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED -> {
                    track = file.addTrack(encoder.outputFormat)
                    file.start()
                }
                index >= 0 -> {
                    try {
                        if (info.size > 0 && info.flags and MediaCodec.BUFFER_FLAG_CODEC_CONFIG == 0) {
                            file.writeSampleData(track, checkNotNull(encoder.getOutputBuffer(index)), info)
                            samples++
                        }
                    } finally { encoder.releaseOutputBuffer(index, false) }
                    if (info.flags and MediaCodec.BUFFER_FLAG_END_OF_STREAM != 0) return
                }
            }
        }
        error("Video encoder timed out")
    }

    private fun stop(save: Boolean) {
        val temporary = partial ?: return
        try {
            if (save && last >= 0L) {
                drain(true)
                if (track >= 0 && samples > 0) {
                    muxer?.stop()
                    check(temporary.renameTo(File(directory, temporary.nameWithoutExtension + ".mp4")))
                }
            }
        } finally {
            encode(null, 0L)
            runCatching { input?.release() }
            runCatching { codec?.stop() }
            runCatching { codec?.release() }
            runCatching { muxer?.release() }
            input = null
            codec = null
            muxer = null
            partial = null
            temporary.delete()
            refresh()
        }
    }

    private fun releasePlayer() {
        player?.release()
        player = null
        current = -1
        completed = false
        previous = -1f
        requested = -1f
    }

    fun pause() {
        releasePlayer()
        runCatching { stop(true) }.onFailure { Log.e("OSV", "Closing video", it) }
        publish(clips.size, 0f, 0f, false, 1)
    }

    fun update(command: FloatArray, output: Surface) {
        try {
            val now = System.nanoTime()
            val recording = command[0] > 0
            if (!recording || now - first >= 60_000_000_000L) stop(true)
            if (recording) {
                if (codec == null) start(now)
                drain(false)
                if (last < 0 || now - last >= 32_000_000L) {
                    check(encode(input, now - first))
                    last = now
                }
            }
            val clip = command[1].toInt()
            if (clip != current) {
                releasePlayer()
                if (clip >= 0) {
                    val video = MediaPlayer()
                    player = video
                    video.setDataSource(clips[clip].absolutePath)
                    video.setSurface(output)
                    video.setOnCompletionListener { completed = true }
                    video.setOnSeekCompleteListener { requested = -1f }
                    video.prepare()
                    current = clip
                }
            }
            val video = player
            if (video == null) {
                publish(clips.size, 0f, 0f, false, 0)
                return
            }
            val time = command[3]
            if (previous >= 0 && time != previous) {
                requested = time
                completed = false
                video.seekTo((time * 1000).toInt())
            }
            val playing = command[2] > 0 && !completed
            if (playing != video.isPlaying) {
                if (playing) video.start() else video.pause()
            }
            val length = video.duration / 1000f
            previous = when {
                completed -> length
                requested >= 0 -> requested
                else -> video.currentPosition / 1000f
            }
            publish(clips.size, previous, length, playing, 0)
        } catch (e: Exception) {
            Log.e("OSV", "Video failure", e)
            releasePlayer()
            stop(false)
            publish(clips.size, 0f, 0f, false, -1)
        }
    }
}
