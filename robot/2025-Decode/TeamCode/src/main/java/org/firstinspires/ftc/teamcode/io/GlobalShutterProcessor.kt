package org.firstinspires.ftc.teamcode.io

import android.graphics.Canvas
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration
import org.firstinspires.ftc.vision.VisionProcessor
import org.opencv.core.Mat
import org.opencv.imgproc.Imgproc


class GlobalShutterProcessor : VisionProcessor {

    @Volatile
    var latestFrame: Mat? = null

    override fun init(width: Int, height: Int, calibration: CameraCalibration?) {
        // Called once when the camera starts
    }

    override fun processFrame(frame: Mat, captureTimeNanos: Long): Any? {
        Imgproc.cvtColor(frame, frame, Imgproc.COLOR_RGB2YCrCb)

        latestFrame = frame.clone()

        return null
    }

    override fun onDrawFrame(
        canvas: Canvas?,
        onscreenWidth: Int,
        onscreenHeight: Int,
        scaleBmpPxToCanvasPx: Float,
        scaleCanvasDensity: Float,
        userContext: Any?
    ) {
        // Optional: draw overlays
    }
}
