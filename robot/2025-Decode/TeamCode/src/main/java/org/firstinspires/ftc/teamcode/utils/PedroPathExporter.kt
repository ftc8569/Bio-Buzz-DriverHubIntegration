package org.firstinspires.ftc.teamcode.utils

/**
 * Exports AutoPaths to PedroPathing visualizer .pp file format (JSON).
 * The .pp format is used by https://visualizer.pedropathing.com/
 *
 * Uses plain string building to avoid org.json dependency in unit tests.
 */
object PedroPathExporter {

    private val LINE_COLORS = listOf(
        "#4CAF50", "#2196F3", "#FF9800", "#E91E63",
        "#9C27B0", "#00BCD4", "#FF5722", "#795548"
    )

    fun export(autoPaths: AutoPaths): String {
        val segments = autoPaths.allSegments()
        val sb = StringBuilder()
        sb.appendLine("{")

        // startPoint
        sb.appendLine("  \"startPoint\": {")
        sb.appendLine("    \"x\": ${autoPaths.startingPose.x},")
        sb.appendLine("    \"y\": ${autoPaths.startingPose.y},")
        sb.appendLine("    \"heading\": \"constant\",")
        sb.appendLine("    \"degrees\": ${Math.toDegrees(autoPaths.startingPose.heading)}")
        sb.appendLine("  },")

        // lines
        sb.appendLine("  \"lines\": [")
        for ((i, seg) in segments.withIndex()) {
            sb.appendLine("    {")
            sb.append("      \"endPoint\": { \"x\": ${seg.end.x}, \"y\": ${seg.end.y}, ")
            if (seg.useTangentHeading) {
                sb.appendLine("\"heading\": \"tangential\", \"reverse\": false },")
            } else {
                sb.appendLine("\"heading\": \"linear\", \"startDeg\": ${Math.toDegrees(seg.startHeading)}, \"endDeg\": ${Math.toDegrees(seg.endHeading)} },")
            }
            if (seg.controlPoint != null) {
                sb.appendLine("      \"controlPoints\": [{ \"x\": ${seg.controlPoint.x}, \"y\": ${seg.controlPoint.y} }],")
            } else {
                sb.appendLine("      \"controlPoints\": [],")
            }
            sb.appendLine("      \"color\": \"${LINE_COLORS[i % LINE_COLORS.size]}\",")
            sb.appendLine("      \"name\": \"path_$i\"")
            sb.append("    }")
            if (i < segments.size - 1) sb.append(",")
            sb.appendLine()
        }
        sb.appendLine("  ],")

        // shapes (empty)
        sb.appendLine("  \"shapes\": []")

        sb.appendLine("}")
        return sb.toString()
    }

    fun exportToFile(autoPaths: AutoPaths, filePath: String) {
        java.io.File(filePath).writeText(export(autoPaths))
    }
}
