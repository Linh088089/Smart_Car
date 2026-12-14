package com.smartcar.controller

import android.util.Log
import android.webkit.JavascriptInterface

/**
 * Restricted bridge exposed to the dashboard as `SmartCarNativeWs`.
 * It can ONLY talk to the fixed ESP32 endpoint inside [NativeWsClient]; JavaScript supplies no address,
 * no headers and no raw bytes - just JSON text frames, which the ESP32 itself validates.
 */
class NativeWsBridge(private val client: NativeWsClient) {
    @JavascriptInterface fun connect(): Int { Log.i("SMART_CAR_WS", "bridge connect"); return client.connect() }
    @JavascriptInterface fun send(text: String): Boolean = client.send(text)
    @JavascriptInterface fun close(code: Int, reason: String) {
        Log.i("SMART_CAR_WS", "bridge close requested by page code=$code reason='${reason.take(60)}' open=${client.isOpen()}")
        client.close(if (code in 1000..4999) code else 1000, reason.take(60))
    }
    @JavascriptInterface fun isOpen(): Boolean = client.isOpen()
    @JavascriptInterface fun bufferedAmount(): Int = client.bufferedAmount()
}
