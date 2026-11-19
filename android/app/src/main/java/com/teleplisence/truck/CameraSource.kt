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
 * Front ("selfie") camera → upright JPEG frames. The phone is mounted sideways, so the frame is
 * rotated by CameraX to the landscape orientation that puts the vehicle's up at the top.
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

    private val exec = Executors.newSingleThreadExecutor()
    private var provider: ProcessCameraProvider? = null
    private var lastNs = 0L
    private var count = 0; private var windowNs = 0L
    private val out = ByteArrayOutputStream(64 * 1024)

    /** cameraOnLeft: the lens is at the truck's left end, so the phone's top points left. */
    fun start(cameraOnLeft: Boolean) {
        val fut = ProcessCameraProvider.getInstance(ctx)
        fut.addListener({
            try {
                val p = fut.get(); provider = p
                p.unbindAll()
                val analysis = ImageAnalysis.Builder()
                    .setResolutionSelector(
                        ResolutionSelector.Builder().setResolutionStrategy(
                            ResolutionStrategy(Size(640, 480), ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER)
                        ).build()
                    )
                    .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                    .setOutputImageRotationEnabled(true)
                    .setTargetRotation(if (cameraOnLeft) Surface.ROTATION_270 else Surface.ROTATION_90)
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()
                analysis.setAnalyzer(exec) { img ->
                    try {
                        val now = System.nanoTime()
                        if (wanted() && now - lastNs >= 1_000_000_000L / targetFps) {
                            lastNs = now
                            val bmp = img.toBitmap()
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
                p.bindToLifecycle(owner, CameraSelector.DEFAULT_FRONT_CAMERA, analysis)
                lastError = null
            } catch (t: Throwable) {
                lastError = t.message
                Log.e(TAG, "camera start failed", t)
            }
        }, ContextCompat.getMainExecutor(ctx))
    }

    fun stop() {
        ContextCompat.getMainExecutor(ctx).execute { provider?.unbindAll() }
    }

    companion object { const val TAG = "CameraSource" }
}
