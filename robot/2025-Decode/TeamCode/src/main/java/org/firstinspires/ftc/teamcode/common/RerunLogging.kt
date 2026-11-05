package org.firstinspires.ftc.teamcode.common

class RerunLogging private constructor(
    val name: String,
): AutoCloseable {
    init {
        System.loadLibrary("rerun")
    }

    private external fun connect(name: String, url: String): Long
    private external fun checkConnection(connection: Long, timeout: Double): Boolean
    private external fun save(name: String, path: String): Long
    private external fun destroy(rec: Long)

    private var ptr: Long = 0
    private var connectionWarningLogged = false

    var isConnected: Boolean = false
        private set

    private fun logConnectionUnavailable(message: String? = null) {
        if (connectionWarningLogged) {
            return
        }

        val details = message ?: "RerunLogging[$name]: rerun logging disabled (no active connection)."
        System.err.println(details)
        connectionWarningLogged = true
    }

    private inline fun withConnection(block: (Long) -> Unit) {
        val handle = ptr
        if (!isConnected) {
            logConnectionUnavailable()
            return
        }

        block(handle)
    }

    companion object {
        fun connect(name: String, url: String): RerunLogging {
            val rr = RerunLogging(name)
            rr.ptr = rr.connect(name, url)
            if (rr.ptr == 0L) {
                rr.logConnectionUnavailable(
                    "RerunLogging[${rr.name}]: failed to connect to $url; rerun logging disabled.",
                )
                rr.isConnected = false
            } else {
                rr.isConnected = rr.checkConnection(rr.ptr, 3.0)
            }
            return rr
        }

        fun save(name: String, path: String): RerunLogging {
            val rr = RerunLogging(name)
            rr.ptr = rr.save(name, path)

            rr.isConnected = rr.ptr != 0L
            return rr
        }
    }

    override fun close() {
        val handle = ptr
        if (handle == 0L) {
            return
        }

        destroy(handle)
        ptr = 0
    }
}