package com.teleplisence.truck

import android.content.Context
import android.graphics.Bitmap
import android.util.Log
import android.util.Size
import android.view.Surface
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import java.io.ByteArrayOutputStream
import java.util.concurrent.Executors

/**
 * Main (rear) camera → upright 16:10 JPEG frames.
 *
 * The phone lies flat on the roof, screen up, its top end over the hood, so the main camera looks
 * straight down at a small 45° mirror on the hood that shows it the view ahead. In portrait the
 * frame's top is the truck's forward; seen through the mirror the view ahead comes out upside
 * down and mirrored left↔right, which [Flip.BOTH] undoes (checked on the truck: flipping only
 * top↕bottom left it mirrored). The frame is portrait (the sensor's long side runs along the truck), so the middle
 * 16:10 band is cut out: the horizontal field of view is the sensor's short side.
 * Output is the same 640 × 400 the simulator, SLAM and cockpit expect.
 */
class CameraSource(
    private val ctx: Context,
    private val owner: LifecycleOwner,
    private val wanted: () -> Boolean,
    private val onJpeg: (ByteArray, Int, Int) -> Unit,
) {
    @Volatile var fps = 0; private set
    @Volatile var size = Size(0, 0); private set
    @Volatile var lastError: String? = null; private set
    @Volatile var targetFps = 15
    @Volatile var jpegQuality = 60
    @Volatile var flip = Flip.BOTH

    /** How to turn the mirrored picture upright. If the mirror sits differently, cycle in settings. */
    enum class Flip(val label: String, val sx: Float, val sy: Float) {
        // BOTH is right for the hood mirror (checked on the truck: VERTICAL alone left it mirrored)
        BOTH("mirror fix", -1f, -1f), NONE("as is", 1f, 1f), HORIZONTAL("left↔right", -1f, 1f), VERTICAL("top↕bottom", 1f, -1f)
    }

    private val exec = Executors.newSingleThreadExecutor()
    private var provider: ProcessCameraProvider? = null
    /** Sensor exposure time of the frame being sent (ns, the camera's timestamp base: normally elapsedRealtimeNanos). */
    @Volatile var frameNs = 0L
    private var lastNs = 0L
    private var count = 0; private var windowNs = 0L
    private val out = ByteArrayOutputStream(64 * 1024)

    fun start() {
        val fut = ProcessCameraProvider.getInstance(ctx)
        fut.addListener({
            try {
                val p = fut.get(); provider = p
                p.unbindAll()
                val analysis = ImageAnalysis.Builder()
                    .setResolutionSelector(
                        ResolutionSelector.Builder().setResolutionStrategy(
                            ResolutionStrategy(Size(1280, 960), ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER)
                        ).build()
                    )
                    .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                    .setOutputImageRotationEnabled(true)
                    .setTargetRotation(Surface.ROTATION_0) // portrait: frame top = phone top = truck forward
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()
                analysis.setAnalyzer(exec) { img ->
                    try {
                        val now = System.nanoTime()
                        if (wanted() && now - lastNs >= 1_000_000_000L / targetFps) {
                            lastNs = now
                            frameNs = img.imageInfo.timestamp
                            val bmp = upright(img.toBitmap())
                            out.reset()
                            bmp.compress(Bitmap.CompressFormat.JPEG, jpegQuality, out)
                            size = Size(bmp.width, bmp.height)
                            onJpeg(out.toByteArray(), bmp.width, bmp.height)
                            count++
                        }
                        if (now - windowNs >= 1_000_000_000L) { fps = count; count = 0; windowNs = now }
                    } catch (t: Throwable) {
                        lastError = t.message
                    } finally {
                        img.close()
                    }
                }
                p.bindToLifecycle(owner, CameraSelector.DEFAULT_BACK_CAMERA, analysis)
                lastError = null
            } catch (t: Throwable) {
                lastError = t.message
                Log.e(TAG, "camera start failed", t)
            }
        }, ContextCompat.getMainExecutor(ctx))
    }

    /** Middle 16:10 band of the (portrait) frame, flipped upright and scaled to 640 × 400. */
    private fun upright(src: Bitmap): Bitmap {
        val w = src.width
        val bandH = minOf(src.height, (w / 1.6f).toInt())
        val y0 = (src.height - bandH) / 2
        val f = flip
        val m = android.graphics.Matrix().apply { setScale(f.sx * OUT_W / w, f.sy * OUT_H / bandH.toFloat()) }
        return Bitmap.createBitmap(src, 0, y0, w, bandH, m, true)
    }

    fun stop() {
        ContextCompat.getMainExecutor(ctx).execute { provider?.unbindAll() }
    }

    companion object { const val TAG = "CameraSource"; const val OUT_W = 640f; const val OUT_H = 400f }
}
