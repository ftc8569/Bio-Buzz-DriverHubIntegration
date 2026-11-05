package org.firstinspires.ftc.teamcode.utils

import org.apache.commons.math3.filter.DefaultMeasurementModel
import org.apache.commons.math3.filter.DefaultProcessModel
import org.apache.commons.math3.filter.KalmanFilter
import org.apache.commons.math3.linear.ArrayRealVector
import org.apache.commons.math3.linear.MatrixUtils

class Kalman2DFusion(
    private val processNoise: Double,
    private val measurementNoise: Double = 5.0
) {
    // State is just [x, y] - no velocity needed since odometry gives us deltas
    private var state = ArrayRealVector(2)
    private var covariance = MatrixUtils.createRealIdentityMatrix(2)
    private var lastTime: Double? = null
    private var initialized = false
    private var kf: KalmanFilter? = null

    fun update(
        time: Double,
        odomDx: Double,
        odomDy: Double,
        odomAbsX: Double,
        odomAbsY: Double,
        cam1: Pair<Double, Double>?,
        cam2: Pair<Double, Double>?
    ): Pair<Double, Double> {

        // Initialize state to first odometry reading
        if (!initialized) {
            state = ArrayRealVector(doubleArrayOf(odomAbsX, odomAbsY))
            lastTime = time
            initialized = true
            return Pair(state.getEntry(0), state.getEntry(1))
        }

        val dt = time - (lastTime ?: return Pair(state.getEntry(0), state.getEntry(1)))
        lastTime = time

        // -------------------------
        // State Transition (identity - position doesn't change on its own)
        // -------------------------
        val F = MatrixUtils.createRealIdentityMatrix(2)

        // -------------------------
        // Control Matrix (odometry deltas add directly to position)
        // -------------------------
        val B = MatrixUtils.createRealIdentityMatrix(2)

        val u = ArrayRealVector(doubleArrayOf(odomDx, odomDy))

        // -------------------------
        // Process Noise (scales with dt)
        // -------------------------
        val Q = MatrixUtils.createRealIdentityMatrix(2).scalarMultiply(processNoise * dt)

        // -------------------------
        // Measurement Model (Cameras observe position directly)
        // -------------------------
        val H = MatrixUtils.createRealIdentityMatrix(2)

        // Cameras are noisy → larger R means less trust in camera
        val R = MatrixUtils.createRealIdentityMatrix(2).scalarMultiply(measurementNoise)

        // -------------------------
        // Predict Step (always runs with odometry)
        // -------------------------
        // x_pred = F * x + B * u = x + [dx, dy]
        val predictedState = F.operate(state).add(B.operate(u))
        // P_pred = F * P * F^T + Q = P + Q
        val predictedCovariance = F.multiply(covariance).multiply(F.transpose()).add(Q)

        // -------------------------
        // Update Step (only when camera data available)
        // -------------------------
        if (cam1 != null || cam2 != null) {
            val processModel = DefaultProcessModel(F, B, Q, predictedState, predictedCovariance)
            val measurementModel = DefaultMeasurementModel(H, R)
            kf = KalmanFilter(processModel, measurementModel)

            // Correct using cameras (no predict needed, we already predicted)
            cam1?.let {
                kf!!.correct(ArrayRealVector(doubleArrayOf(it.first, it.second)))
            }
            cam2?.let {
                kf!!.correct(ArrayRealVector(doubleArrayOf(it.first, it.second)))
            }

            state = ArrayRealVector(kf!!.stateEstimation.clone())
            covariance = kf!!.errorCovarianceMatrix.copy()
        } else {
            // No camera data - just use the predicted state from odometry
            state = ArrayRealVector(predictedState.toArray())
            covariance = predictedCovariance
        }

        return Pair(state.getEntry(0), state.getEntry(1))
    }
}