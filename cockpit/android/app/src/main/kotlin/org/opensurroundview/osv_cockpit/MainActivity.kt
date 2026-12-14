package org.opensurroundview.osv_cockpit

import android.content.res.AssetManager
import android.os.Handler
import android.os.HandlerThread
import android.view.Surface
import io.flutter.embedding.android.FlutterActivity
import io.flutter.embedding.engine.FlutterEngine
import io.flutter.plugin.common.MethodChannel
import io.flutter.view.TextureRegistry
import java.io.File
import java.util.concurrent.CountDownLatch

class MainActivity : FlutterActivity() {
    companion object {
        init { System.loadLibrary("osv_bridge") }
    }

    private external fun createHost(): Long
    private external fun attachHost(host: Long, surface: Surface, assets: AssetManager): Long
    private external fun tickHost(host: Long, media: FloatArray): Int
    private external fun encodeHost(host: Long, surface: Surface?, time: Long): Boolean
    private external fun mediaHost(host: Long, count: Int, position: Float, duration: Float, playing: Boolean, status: Int)
    private external fun pauseHost(host: Long)
    private external fun destroyHost(host: Long)

    private val thread = HandlerThread("OSV-GL").apply { start() }
    private val render = Handler(thread.looper)
    private var producer: TextureRegistry.SurfaceProducer? = null
    private var channel: MethodChannel? = null
    private var host = 0L
    private var runtime = 0L
    private var output: TextureRegistry.SurfaceProducer? = null
    private val media = FloatArray(4)
    private val recorder by lazy {
        Dashcam(File(filesDir, "recordings"),
            { surface, time -> encodeHost(host, surface, time) },
            { count, time, duration, playing, status -> mediaHost(host, count, time, duration, playing, status) })
    }
    private var resumed = false

    // All EGL access, including teardown and the first swap, stays on one thread.
    private var playback: Surface? = null
    private val tick = object : Runnable {
        private var lastDraw = -100L

        override fun run() {
            val start = android.os.SystemClock.uptimeMillis()
            if (host == 0L) return
            val result = tickHost(host, media)
            if (result < 0) return
            if (result > 0) {
                lastDraw = start
                recorder.update(media, playback ?: return)
            }
            // A drag callback can arrive just after an idle tick. Check again
            // briefly during motion instead of losing the entire next frame.
            val delay = when {
                result > 0 -> 15L
                start - lastDraw < 48L -> 2L
                else -> 16L
            }
            render.postAtTime(this, start + delay)
        }
    }

    private fun attach(result: MethodChannel.Result? = null) {
        val texture = producer ?: return
        val surface = texture.surface
        val id = texture.id()
        val video = output ?: return
        val screen = video.surface
        val videoId = video.id()
        render.post {
            render.removeCallbacks(tick)
            if (host == 0L) host = createHost()
            runtime = attachHost(host, surface, assets)
            if (runtime == 0L) {
                result?.error("egl", "EGL / scene initialization failed", null)
            } else {
                playback = screen
                recorder.resume()
                result?.success(listOf(id, runtime, videoId))
                render.post(tick)
            }
        }
    }

    private fun detach() {
        val ready = CountDownLatch(1)
        render.post {
            try {
                render.removeCallbacks(tick)
                if (host != 0L) {
                    recorder.pause()
                    playback = null
                    pauseHost(host)
                }
            } finally {
                ready.countDown()
            }
        }
        ready.await()
    }

    override fun configureFlutterEngine(engine: FlutterEngine) {
        super.configureFlutterEngine(engine)
        channel = MethodChannel(engine.dartExecutor.binaryMessenger, "osv/host").also {
            it.setMethodCallHandler { call, result ->
                if (call.method != "start") {
                    result.notImplemented()
                    return@setMethodCallHandler
                }
                if (producer == null) {
                    val metrics = resources.displayMetrics
                    val w = maxOf(metrics.widthPixels, metrics.heightPixels)
                    val h = minOf(metrics.widthPixels, metrics.heightPixels)
                    // Use the full 1080p pixel budget on extra-wide phones.
                    val budget = kotlin.math.sqrt(1920.0 * 1080.0 * w / h).toInt()
                    val width = minOf(w, budget.coerceIn(1920, 2160))
                    val height = ((width * h + w / 2) / w).coerceAtLeast(2)
                    output = engine.renderer.createSurfaceProducer().apply {
                        setSize(1280, 720)
                        setCallback(object : TextureRegistry.SurfaceProducer.Callback {
                            override fun onSurfaceAvailable() { if (resumed) attach() }
                            override fun onSurfaceCleanup() { detach() }
                        })
                    }
                    producer = engine.renderer.createSurfaceProducer().apply {
                        setSize(width, height)
                        setCallback(object : TextureRegistry.SurfaceProducer.Callback {
                            override fun onSurfaceAvailable() { if (resumed) attach() }
                            override fun onSurfaceCleanup() { detach() }
                        })
                    }
                }
                attach(result)
            }
        }
    }

    override fun onResume() {
        super.onResume()
        resumed = true
        if (producer != null) attach()
    }

    override fun onPause() {
        resumed = false
        if (producer != null) detach()
        super.onPause()
    }

    override fun cleanUpFlutterEngine(engine: FlutterEngine) {
        channel?.setMethodCallHandler(null)
        producer?.setCallback(null)
        output?.setCallback(null)
        detach()
        producer?.release()
        producer = null
        output?.release()
        output = null
        render.post { destroyHost(host); host = 0L }
        thread.quitSafely()
        super.cleanUpFlutterEngine(engine)
    }
}
