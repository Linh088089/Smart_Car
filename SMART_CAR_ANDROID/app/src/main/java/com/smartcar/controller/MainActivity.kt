package com.smartcar.controller

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import android.os.SystemClock
import android.speech.tts.TextToSpeech
import android.speech.tts.UtteranceProgressListener
import android.util.Log
import android.webkit.WebChromeClient
import android.webkit.WebResourceRequest
import android.webkit.WebView
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.os.Build
import android.webkit.WebViewClient
import androidx.activity.ComponentActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import java.util.Locale

class MainActivity : ComponentActivity(), TextToSpeech.OnInitListener {
    private lateinit var webView: WebView
    private lateinit var voiceBridge: OfflineVoiceBridge
    private lateinit var nativeWs: NativeWsClient
    @Volatile private var wifiNetwork: android.net.Network? = null
    private var wifiCallback: ConnectivityManager.NetworkCallback? = null
    // v6: Sherpa-ONNX Zipformer-30M INT8 replaces Vosk+grammar; Vosk kept in OfflineVoiceEngine.kt for rollback.
    private lateinit var voiceEngine: SherpaVoiceEngine
    private var selfTest = false
    private var tts: TextToSpeech? = null
    private val voiceAudio = VoiceAudioPolicy(SystemClock::elapsedRealtime)
    @Volatile private var ttsReady = false
    @Volatile private var ttsViAvailable = false
    private var ttsSelfTest = false
    private val dashboardOrigin = "http://192.168.4.1"
    private val micRequestCode = 4101

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        if (android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.O_MR1) {
            setShowWhenLocked(true)
            setTurnScreenOn(true)
        } else {
            @Suppress("DEPRECATION")
            window.addFlags(
                android.view.WindowManager.LayoutParams.FLAG_SHOW_WHEN_LOCKED or
                android.view.WindowManager.LayoutParams.FLAG_TURN_SCREEN_ON
            )
        }
        window.addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        webView = WebView(this)
        setContentView(webView)
        // Bind the WebView process to the Wi-Fi network that hosts the ESP32 AP.
        // Without this Huawei HwWebview returns ERR_INTERNET_DISCONNECTED because
        // 192.168.4.1 has no internet and the system default network is ANIMEBEST.
        bindToWifiNetwork()
        WebView.setWebContentsDebuggingEnabled(BuildConfig.DEBUG)

        webView.settings.javaScriptEnabled = true
        webView.settings.domStorageEnabled = true
        webView.settings.allowFileAccess = false
        webView.settings.allowContentAccess = false
        webView.settings.mixedContentMode = android.webkit.WebSettings.MIXED_CONTENT_COMPATIBILITY_MODE
        webView.webViewClient = object : WebViewClient() {
            override fun onPageFinished(view: WebView, url: String) {
                super.onPageFinished(view, url)
                Log.i("SMART_CAR_WEBVIEW", "VOICE_PAGE_READY")
                syncVoiceStatus()
            }
            override fun shouldOverrideUrlLoading(view: WebView, request: WebResourceRequest): Boolean {
                val url = request.url
                return if (url.scheme == "http" && url.host == "192.168.4.1" && (url.port == -1 || url.port == 80)) {
                    false
                } else {
                    Log.w("SMART_CAR_WEBVIEW", "blocked_navigation=${url.scheme}://${url.host}")
                    true
                }
            }
        }
        webView.webChromeClient = object : WebChromeClient() {}

        selfTest = BuildConfig.DEBUG && intent.getBooleanExtra("asr_selftest", false)
        ttsSelfTest = BuildConfig.DEBUG && intent.getBooleanExtra("tts_selftest", false)
        voiceEngine = SherpaVoiceEngine(
            context = this,
            onTranscript = { token, text, validUntil ->
                val payload = org.json.JSONObject().put("sessionToken", token).put("transcript", text)
                webView.post {
                    if (!isDestroyed && voiceEngine.isCurrentCapture(token)) {
                        if (SystemClock.elapsedRealtime() > validUntil) {
                            voiceEngine.expireFinal(token)
                            return@post
                        }
                        webView.evaluateJavascript("typeof window.__smartCarNativeVoiceResult==='function' && window.__smartCarNativeVoiceResult($payload)", null)
                    }
                }
            },
            onStatus = { status ->
                webView.post { if (!isDestroyed) notifyVoiceStatus(status) }
                if (selfTest && status == "READY") webView.post { if (!isDestroyed) startSelfTest() }
            },
            onCaptureError = { token, status ->
                webView.post {
                    if (!isDestroyed && voiceEngine.isLatestCapture(token)) notifyVoiceStatus(status)
                }
            },
            onPartial = { token, text, validUntil ->
                val payload = org.json.JSONObject().put("sessionToken", token).put("partial", text)
                webView.post {
                    if (!isDestroyed && voiceEngine.isCurrentCapture(token) && SystemClock.elapsedRealtime() <= validUntil) {
                        webView.evaluateJavascript("typeof window.__smartCarNativeVoicePartial==='function' && window.__smartCarNativeVoicePartial($payload)", null)
                    }
                }
            }
        )
        val bridge = OfflineVoiceBridge(
            engine = voiceEngine,
            onError = { reason ->
                val safe = org.json.JSONObject.quote(reason)
                webView.post { webView.evaluateJavascript("window.__smartCarNativeVoiceError($safe)", null) }
            },
            micGranted = { ContextCompat.checkSelfPermission(this, Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED },
            requestMic = { runOnUiThread { ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.RECORD_AUDIO), micRequestCode) } },
            startCapture = ::startVoiceCapture,
            stopCapture = { voiceAudio.stop(voiceEngine::stop) },
            speak = ::speakTts
        )
        voiceBridge = bridge
        webView.addJavascriptInterface(bridge, "SmartCarNativeVoice")
        nativeWs = NativeWsClient(
            network = { wifiNetwork },
            onOpen = { gen -> webView.post { webView.evaluateJavascript("window.__scWsEvent&&window.__scWsEvent('open',$gen,null)", null) } },
            onMessage = { gen, text -> webView.post { webView.evaluateJavascript("window.__scWsEvent&&window.__scWsEvent('message',$gen,${org.json.JSONObject.quote(text)})", null) } },
            onClose = { gen, code, reason -> webView.post { webView.evaluateJavascript("window.__scWsEvent&&window.__scWsEvent('close',$gen,${org.json.JSONObject.quote("$code:$reason")})", null) } }
        )
        webView.addJavascriptInterface(NativeWsBridge(nativeWs), "SmartCarNativeWs")
        tts = TextToSpeech(this, this, "com.google.android.tts")
        Log.i("SMART_CAR_APP", "loading_dashboard=$dashboardOrigin")
        voiceEngine.prepare()
        webView.loadUrl(dashboardOrigin)
    }

    /** Debug-only: `am start --ez asr_selftest true` starts capture without the dashboard so latency can be read from logcat. */
    private fun startSelfTest() {
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) {
            Log.w("SMART_CAR_ASR", "SELFTEST_NO_MIC_PERMISSION"); return
        }
        val token = "a".repeat(32)
        Log.i("SMART_CAR_ASR", "SELFTEST_START ok=${startVoiceCapture(token)}")
    }

@Suppress("DEPRECATION")
    private fun bindToWifiNetwork() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.M) return
        try {
            val cm = getSystemService(ConnectivityManager::class.java) ?: return
            // Find the active Wi-Fi network without requesting CHANGE_NETWORK_STATE.
            val wifiNet = cm.allNetworks.firstOrNull { n ->
                val caps = cm.getNetworkCapabilities(n)
                caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)
            }
            if (wifiNet != null) {
                wifiNetwork = wifiNet
                val ok = cm.bindProcessToNetwork(wifiNet)
                Log.i("SMART_CAR_APP", "BIND_WIFI_NETWORK net=$wifiNet ok=$ok")
            } else {
                Log.w("SMART_CAR_APP", "BIND_WIFI_NETWORK: no wi-fi network found")
            }
            if (wifiCallback == null) {
                val req = NetworkRequest.Builder()
                    .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
                    .build()
                val cb = object : ConnectivityManager.NetworkCallback() {
                    override fun onAvailable(network: android.net.Network) {
                        wifiNetwork = network
                        val ok = cm.bindProcessToNetwork(network)
                        Log.i("SMART_CAR_APP", "WIFI_NETWORK_AVAILABLE net=$network bind=$ok")
                    }
                    override fun onLost(network: android.net.Network) {
                        if (wifiNetwork == network) {
                            wifiNetwork = null
                            cm.bindProcessToNetwork(null)
                            Log.w("SMART_CAR_APP", "WIFI_NETWORK_LOST net=$network")
                            if (::nativeWs.isInitialized && nativeWs.isOpen()) {
                                nativeWs.close(1001, "wifi-lost")
                            }
                        }
                    }
                }
                wifiCallback = cb
                cm.registerNetworkCallback(req, cb)
            }
        } catch (e: Exception) {
            Log.w("SMART_CAR_APP", "BIND_WIFI_NETWORK failed: ${e.message}")
        }
    }

    private fun notifyVoiceStatus(status: String = voiceEngine.status()) {
        val safe = org.json.JSONObject.quote(status)
        webView.evaluateJavascript("typeof window.__smartCarNativeVoiceStatus==='function' && window.__smartCarNativeVoiceStatus($safe)", null)
    }

    private fun syncVoiceStatus() {
        Log.i("SMART_CAR_VOICE", "VOICE_BRIDGE_READY_QUERY status=${voiceEngine.status()} ready=${voiceEngine.isReady()}")
        notifyVoiceStatus()
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == micRequestCode) {
            val granted = grantResults.firstOrNull() == PackageManager.PERMISSION_GRANTED
            Log.i("SMART_CAR_VOICE", if (granted) "MIC_PERMISSION_GRANTED" else "MIC_PERMISSION_DENIED")
            webView.post { webView.evaluateJavascript("typeof window.__smartCarNativeVoicePermission==='function' && window.__smartCarNativeVoicePermission($granted)", null) }
        }
    }

    override fun onPause() {
        // Page lifecycle safety remains authoritative; stop native audio before backgrounding.
        voiceAudio.pause(voiceEngine::stop, ::cancelTts)
        Log.i("SMART_CAR_VOICE", "VOICE_APP_PAUSE")
        webView.evaluateJavascript("typeof window.__smartCarNativeVoiceAppPaused==='function' && window.__smartCarNativeVoiceAppPaused()", null)
        super.onPause()
    }

    override fun onResume() {
        super.onResume()
        voiceAudio.resume()
        Log.i("SMART_CAR_VOICE", "VOICE_APP_RESUME")
        if (::webView.isInitialized) webView.post { syncVoiceStatus() }
    }

    override fun onDestroy() {
        wifiCallback?.let { cb ->
            try { getSystemService(ConnectivityManager::class.java)?.unregisterNetworkCallback(cb) } catch (_: Exception) { }
            wifiCallback = null
        }
        voiceAudio.pause(voiceEngine::stop, ::cancelTts)
        voiceEngine.close()
        if (::nativeWs.isInitialized) nativeWs.close(1001, "app-destroyed")
        tts?.stop()
        tts?.shutdown()
        webView.removeJavascriptInterface("SmartCarNativeVoice")
        webView.destroy()
        super.onDestroy()
    }

    override fun onInit(status: Int) {
        ttsReady = status == TextToSpeech.SUCCESS
        if (!ttsReady) { Log.e("SMART_CAR_TTS", "TTS_INIT_FAILED status=$status"); return }
        val viAvail = tts?.isLanguageAvailable(Locale("vi", "VN")) ?: -99
        val voices = try { tts?.voices?.map { "${it.locale}${if (it.isNetworkConnectionRequired) "(net)" else ""}" }?.sorted()?.joinToString(",") } catch (e: Exception) { "err" }
        Log.i("SMART_CAR_TTS", "TTS_LANG_CHECK vi_result=$viAvail engine=${tts?.defaultEngine} voices_total=${tts?.voices?.size} vi_voices=${tts?.voices?.filter { it.locale.language == "vi" }?.map { it.name + if (it.isNetworkConnectionRequired) "(net)" else "(offline)" }}")
        Log.i("SMART_CAR_TTS", "TTS_VOICES $voices")
        val viResult = tts?.setLanguage(Locale("vi", "VN")) ?: TextToSpeech.LANG_NOT_SUPPORTED
        ttsViAvailable = viResult != TextToSpeech.LANG_NOT_SUPPORTED && viResult != TextToSpeech.LANG_MISSING_DATA
        // No fallback to another language: a non-Vietnamese voice reading Vietnamese text is wrong output. JS shows text instead.
        val voice = tts?.voice
        Log.i("SMART_CAR_TTS", "TTS_VOICE vi_available=$ttsViAvailable voice=${voice?.name} network_required=${voice?.isNetworkConnectionRequired} engine=${tts?.defaultEngine}")
        tts?.setOnUtteranceProgressListener(object : UtteranceProgressListener() {
            override fun onStart(utteranceId: String?) { Log.i("SMART_CAR_TTS", "TTS_START id=$utteranceId") }
            override fun onDone(utteranceId: String?) {
                Log.i("SMART_CAR_TTS", "TTS_DONE id=$utteranceId")
                voiceAudio.completed(utteranceId)
            }
            override fun onStop(utteranceId: String?, interrupted: Boolean) {
                voiceAudio.completed(utteranceId)
            }
            @Deprecated("Deprecated in Java") override fun onError(utteranceId: String?) {
                Log.e("SMART_CAR_TTS", "TTS_ERROR id=$utteranceId")
                voiceAudio.completed(utteranceId)
            }
        })
        Log.i("SMART_CAR_TTS", "TTS_INIT_OK vi_available=$ttsViAvailable")
        // Debug only: speak once the engine is really ready (no vehicle data; fixed sentence is only a TTS check).
        if (ttsSelfTest) webView.postDelayed({ Log.i("SMART_CAR_TTS", "TTS_SELFTEST ok=${speakTts("Tốc độ hiện tại là không mét trên giây")} vi=$ttsViAvailable") }, 500)
        // Notify JS that TTS is available.
        webView.post { webView.evaluateJavascript("typeof window.__smartCarNativeTtsReady==='function' && window.__smartCarNativeTtsReady($ttsViAvailable)", null) }
    }

    private fun cancelTts(): Boolean = tts?.stop() == TextToSpeech.SUCCESS

    private fun startVoiceCapture(token: String): Boolean =
        voiceAudio.start(::cancelTts) { quietAfter -> voiceEngine.start(token, quietAfter) }

    fun speakTts(text: String): Boolean {
        if (!ttsReady || !ttsViAvailable) return false
        return voiceAudio.speak { id ->
            val rc = tts?.speak(text, TextToSpeech.QUEUE_FLUSH, Bundle(), id)
            if (rc == TextToSpeech.SUCCESS) Log.i("SMART_CAR_TTS", "TTS_QUEUED text_len=${text.length} id=$id")
            rc == TextToSpeech.SUCCESS
        }
    }
}
