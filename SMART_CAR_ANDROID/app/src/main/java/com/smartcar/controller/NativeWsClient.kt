package com.smartcar.controller

import android.net.Network
import android.util.Base64
import android.util.Log
import java.io.EOFException
import java.io.InputStream
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.security.MessageDigest
import java.security.SecureRandom
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.atomic.AtomicInteger

/**
 * Minimal RFC 6455 WebSocket client (text frames only) for the ONE fixed endpoint ws://192.168.4.1/ws.
 *
 * Why native: the Huawei WebView network process cannot create sockets on the Internet-less ESP32 AP
 * (CreatePlatformSocket ENETDOWN). A plain java.net.Socket created from the app process and bound to the Wi-Fi
 * Network works. Host, port and path are constants, so the JavaScript bridge cannot reach any other address.
 *
 * Safety contract (mirrors the browser WebSocket the Web adapter already expects):
 *  - one connection generation at a time; callbacks of an old generation are dropped (no replay after reconnect);
 *  - nothing is buffered across a disconnect: [send] fails when not open, it never queues for later;
 *  - bufferedAmount is exposed so the adapter's existing back-pressure rules keep working.
 */
class NativeWsClient(
    private val network: () -> Network?,
    private val onOpen: (generation: Int) -> Unit,
    private val onMessage: (generation: Int, text: String) -> Unit,
    private val onClose: (generation: Int, code: Int, reason: String) -> Unit
) {
    companion object {
        const val HOST = "192.168.4.1"
        const val PORT = 80
        const val PATH = "/ws"
        const val ORIGIN = "http://192.168.4.1"
        private const val CONNECT_TIMEOUT_MS = 3000
        private const val MAX_FRAME = 64 * 1024
        private const val TAG = "SMART_CAR_WS"
    }

    private val generation = AtomicInteger(0)
    @Volatile private var socket: Socket? = null
    @Volatile private var out: OutputStream? = null
    @Volatile private var open = false
    private val pendingBytes = AtomicInteger(0)
    private val writeLock = Any()
    @Volatile private var writeQueue: LinkedBlockingQueue<ByteArray>? = null
    private val random = SecureRandom()

    fun isOpen() = open
    fun bufferedAmount() = pendingBytes.get()

    /** Open a new connection, discarding any previous one. Returns the generation number. */
    @Synchronized
    fun connect(): Int {
        closeInternal(1000, "reconnect", notify = false)
        val gen = generation.incrementAndGet()
        Thread({ run(gen) }, "sc-ws-$gen").apply { isDaemon = true }.start()
        return gen
    }

    @Synchronized
    fun close(code: Int = 1000, reason: String = "client") {
        closeInternal(code, reason, notify = true)
    }

    private fun isPrioritySafetyFrame(text: String): Boolean {
        return text.contains("\"STOP\"") || text.contains("\"ESTOP\"") || text.contains("\"DISARM\"")
    }

    /** Send one text frame asynchronously without blocking the JS thread. Fails immediately if not open or queue full. */
    fun send(text: String): Boolean {
        if (!open) return false
        val q = writeQueue ?: return false
        val payload = text.toByteArray(Charsets.UTF_8)
        if (payload.size > MAX_FRAME) return false
        val frame = encode(0x1, payload)
        if (isPrioritySafetyFrame(text)) {
            q.clear()
            pendingBytes.set(0)
        }
        if (!q.offer(frame)) {
            Log.w(TAG, "WS_SEND_QUEUE_FULL")
            return false
        }
        pendingBytes.addAndGet(frame.size)
        return true
    }

    private fun closeInternal(code: Int, reason: String, notify: Boolean) {
        val gen = generation.get()
        val wasOpen = open
        open = false
        val q = writeQueue
        writeQueue = null
        q?.clear()
        pendingBytes.set(0)
        val s = socket
        socket = null
        out = null
        try { s?.close() } catch (_: Exception) { }
        if (notify && (wasOpen || s != null)) onClose(gen, code, reason)
    }

    private fun run(gen: Int) {
        var s: Socket? = null
        try {
            s = Socket()
            // Bind to the Wi-Fi network that carries 192.168.4.x so Android cannot pick the (absent) mobile/Internet route.
            network()?.let { it.bindSocket(s) }
            s.tcpNoDelay = true
            s.connect(InetSocketAddress(HOST, PORT), CONNECT_TIMEOUT_MS)
            s.soTimeout = 0
            if (generation.get() != gen) { s.close(); return }
            val input = s.getInputStream()
            val output = s.getOutputStream()

            val keyBytes = ByteArray(16).also { random.nextBytes(it) }
            val key = Base64.encodeToString(keyBytes, Base64.NO_WRAP)
            val request = "GET $PATH HTTP/1.1\r\nHost: $HOST\r\nOrigin: $ORIGIN\r\nUpgrade: websocket\r\n" +
                "Connection: Upgrade\r\nSec-WebSocket-Key: $key\r\nSec-WebSocket-Version: 13\r\n\r\n"
            output.write(request.toByteArray(Charsets.US_ASCII)); output.flush()

            val head = readHttpHead(input)
            val status = head.lineSequence().firstOrNull().orEmpty()
            val expected = Base64.encodeToString(
                MessageDigest.getInstance("SHA-1").digest((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").toByteArray(Charsets.US_ASCII)),
                Base64.NO_WRAP)
            val accepted = head.lineSequence().any { it.startsWith("Sec-WebSocket-Accept:", ignoreCase = true) && it.substringAfter(':').trim() == expected }
            if (!status.contains(" 101") || !accepted) {
                Log.w(TAG, "WS_HANDSHAKE_REJECTED status='$status' accept_ok=$accepted")
                throw EOFException("handshake rejected")
            }
            val q = LinkedBlockingQueue<ByteArray>(32)
            synchronized(this) {
                if (generation.get() != gen) { s.close(); return }
                socket = s; out = output; writeQueue = q; open = true
            }
            Thread({
                while (open && generation.get() == gen) {
                    val frame = try { q.poll(200, java.util.concurrent.TimeUnit.MILLISECONDS) } catch (_: InterruptedException) { break } ?: continue
                    try {
                        synchronized(writeLock) {
                            output.write(frame)
                            output.flush()
                        }
                    } catch (e: Exception) {
                        if (generation.get() == gen) {
                            Log.w(TAG, "WS_SEND_FAILED ${e.javaClass.simpleName}")
                            close(1006, "send-failed")
                        }
                        break
                    } finally {
                        pendingBytes.addAndGet(-frame.size)
                    }
                }
            }, "sc-ws-tx-$gen").apply { isDaemon = true }.start()
            Log.i(TAG, "WS_OPEN gen=$gen network_bound=${network() != null}")
            onOpen(gen)
            readLoop(gen, input, output)
        } catch (e: Exception) {
            if (generation.get() == gen) Log.w(TAG, "WS_ERROR gen=$gen ${e.javaClass.simpleName}: ${e.message}")
        } finally {
            val current = generation.get() == gen
            if (current) { val wasOpen = open; open = false; socket = null; out = null; try { s?.close() } catch (_: Exception) { }
                onClose(gen, if (wasOpen) 1006 else 1015, if (wasOpen) "connection-lost" else "connect-failed") }
            else try { s?.close() } catch (_: Exception) { }
        }
    }

    private fun readLoop(gen: Int, input: InputStream, output: OutputStream) {
        val fragments = java.io.ByteArrayOutputStream()
        while (generation.get() == gen) {
            val b0 = input.read(); if (b0 < 0) return
            val b1 = input.read(); if (b1 < 0) return
            val fin = (b0 and 0x80) != 0
            val opcode = b0 and 0x0F
            val masked = (b1 and 0x80) != 0
            var len = (b1 and 0x7F).toLong()
            if (len == 126L) len = ((input.read() shl 8) or input.read()).toLong()
            else if (len == 127L) { len = 0; repeat(8) { len = (len shl 8) or input.read().toLong() } }
            if (len < 0 || len > MAX_FRAME) throw EOFException("frame too large")
            val mask = if (masked) ByteArray(4).also { readFully(input, it) } else null
            val data = ByteArray(len.toInt()).also { readFully(input, it) }
            if (mask != null) for (i in data.indices) data[i] = (data[i].toInt() xor mask[i % 4].toInt()).toByte()
            when (opcode) {
                0x1, 0x0 -> {
                    fragments.write(data)
                    if (fin) {
                        val text = fragments.toString(Charsets.UTF_8.name()); fragments.reset()
                        if (generation.get() == gen) onMessage(gen, text)
                    }
                }
                0x8 -> return
                0x9 -> synchronized(writeLock) { output.write(encode(0xA, data)); output.flush() } // pong
                else -> Unit
            }
        }
    }

    private fun encode(opcode: Int, payload: ByteArray): ByteArray {
        val mask = ByteArray(4).also { random.nextBytes(it) }
        val header = java.io.ByteArrayOutputStream()
        header.write(0x80 or opcode)
        when {
            payload.size < 126 -> header.write(0x80 or payload.size)
            payload.size < 65536 -> { header.write(0x80 or 126); header.write(payload.size shr 8); header.write(payload.size and 0xFF) }
            else -> throw IllegalArgumentException("frame too large")
        }
        header.write(mask)
        val masked = ByteArray(payload.size) { i -> (payload[i].toInt() xor mask[i % 4].toInt()).toByte() }
        header.write(masked)
        return header.toByteArray()
    }

    private fun readFully(input: InputStream, dst: ByteArray) {
        var off = 0
        while (off < dst.size) { val n = input.read(dst, off, dst.size - off); if (n < 0) throw EOFException(); off += n }
    }

    private fun readHttpHead(input: InputStream): String {
        val sb = StringBuilder()
        while (sb.length < 8192) {
            val c = input.read(); if (c < 0) throw EOFException()
            sb.append(c.toChar())
            if (sb.endsWith("\r\n\r\n")) return sb.toString()
        }
        throw EOFException("header too large")
    }
}
