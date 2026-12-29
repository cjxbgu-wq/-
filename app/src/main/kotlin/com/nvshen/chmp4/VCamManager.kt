package com.nvshen.chmp4

import android.content.Context
import android.media.Image
import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaExtractor
import android.media.MediaFormat
import android.media.MediaPlayer
import android.util.Log
import kotlinx.coroutines.*
import java.io.File
import java.nio.ByteBuffer

/** 每一轮本地视频播放的显示时钟；EOS 重播时必须建立新的 PTS 原点。 */
internal class DecodeLoopClock {
    private var basePtsUs = Long.MIN_VALUE
    private var baseNano = 0L

    var completedLoops = 0
        private set

    fun delayMillisForFrame(ptsUs: Long, nowNano: Long): Long {
        if (basePtsUs == Long.MIN_VALUE) {
            basePtsUs = ptsUs
            baseNano = nowNano
            return 0L
        }
        val elapsedUs = ptsUs - basePtsUs
        if (elapsedUs <= 0L) return 0L
        val targetNano = baseNano + elapsedUs * 1000L
        val sleepMs = (targetNano - nowNano) / 1_000_000L
        return if (sleepMs in 1..100) sleepMs else 0L
    }

    fun resetForNextLoop() {
        basePtsUs = Long.MIN_VALUE
        baseNano = 0L
        completedLoops++
    }
}

internal enum class DecodePassEnd {
    END_OF_STREAM, WATCHDOG_TIMEOUT, NO_VIDEO, DECODER_INIT_FAILED, CANCELLED
}

/** 正常 EOS 完整重建 decoder/extractor，避免依赖厂商 codec 的 EOS 后 flush 行为。 */
internal class DecodeLoopController {
    var completedLoops = 0
        private set

    fun onPassFinished(end: DecodePassEnd): Long {
        if (end == DecodePassEnd.END_OF_STREAM) completedLoops++
        return when (end) {
            DecodePassEnd.END_OF_STREAM -> 30L
            DecodePassEnd.WATCHDOG_TIMEOUT -> 200L
            DecodePassEnd.NO_VIDEO, DecodePassEnd.DECODER_INIT_FAILED -> 1000L
            DecodePassEnd.CANCELLED -> 0L
        }
    }
}

internal data class DisplayTransform(val rotation: Int, val mirror: Boolean)

internal fun normalizeDisplayRotation(degrees: Int): Int {
    val normalized = ((degrees % 360) + 360) % 360
    return if (normalized == 90 || normalized == 180 || normalized == 270) normalized else 0
}

/** 参考自动路径是 270°－视频元数据角度并独立镜像；手动路径完全使用用户设置。 */
internal fun resolveDisplayTransform(
    auto: Boolean,
    metadataRotation: Int,
    manualRotation: Int,
    manualMirror: Boolean
): DisplayTransform {
    return if (auto) {
        DisplayTransform(normalizeDisplayRotation(270 - normalizeDisplayRotation(metadataRotation)), true)
    } else {
        DisplayTransform(normalizeDisplayRotation(manualRotation), manualMirror)
    }
}

private fun colorMetadata(format: MediaFormat, key: String, fallback: Int): Int {
    return try {
        if (format.containsKey(key)) format.getInteger(key) else fallback
    } catch (_: Exception) {
        fallback
    }
}

class VCamManager(private val context: Context) {

    companion object {
        private const val TAG = "VCamManager"
        private const val DEFAULT_W = 1280
        private const val DEFAULT_H = 720
        private const val SHM_PATH = "/data/local/tmp/vcam_shm"
        private const val HOOK_TMP_PATH = "/data/local/tmp/libvcam_hook.so"
        private const val INJECTOR_TMP_PATH = "/data/local/tmp/libvcam_injector.so"
        private const val HOOK_LOG_PATH = "/data/local/tmp/vcam_hook.log"

        @Volatile
        var current: VCamManager? = null
            private set

        init { System.loadLibrary("vcam") }

        @JvmStatic external fun nativeInit(width: Int, height: Int): Boolean
        @JvmStatic external fun nativeSetEnabled(enabled: Boolean)
        @JvmStatic external fun nativeSetMirror(mirror: Boolean)
        @JvmStatic external fun nativeSetRotation(degrees: Int)
        @JvmStatic external fun nativeWriteFrameYUV(
            data: ByteArray,
            width: Int,
            height: Int,
            colorStandard: Int,
            colorRange: Int
        ): Boolean
        @JvmStatic external fun nativeClearFrame()
        @JvmStatic external fun nativeDestroy()
        @JvmStatic external fun nativeGetReadSeq(): Int
        @JvmStatic external fun nativeGetWriteSeq(): Int
    }

    enum class Source { NONE, VIDEO_FILE, RTMP }

    var currentSource = Source.NONE
        private set

    var vcamActive = false
        private set

    private val prefs = context.getSharedPreferences("vcam_settings", Context.MODE_PRIVATE)

    val mirror: Boolean get() = prefs.getBoolean("PlayMirror", false)
    val rotation: Int get() = normalizeDisplayRotation(prefs.getInt("PlayAngle", 0))
    val autoRotate: Boolean get() = prefs.getBoolean("PlayAutoRotate", true)

    @Volatile private var metadataRotation = 0

    private val displayTransform: DisplayTransform
        get() = resolveDisplayTransform(autoRotate, metadataRotation, rotation, mirror)
    val displayRotation: Int get() = displayTransform.rotation
    val displayMirror: Boolean get() = displayTransform.mirror

    private var pendingW = DEFAULT_W
    private var pendingH = DEFAULT_H
    private var pendingVideoPath: String? = null

    private var decodeJob: Job? = null
    private var mediaPlayer: MediaPlayer? = null
    private val scope = CoroutineScope(Dispatchers.Default + SupervisorJob())

    @Volatile private var starting = false
    @Volatile private var stopping = false

    @Volatile var lastInjectorOutput: String = ""
        private set
    @Volatile var lastError: String = ""
        private set

    private var lastInjectedPid: Int = -1

    fun start(): Boolean {
        synchronized(this) {
            if (vcamActive) { Log.w(TAG, "Already active"); return true }
            if (starting) { Log.w(TAG, "Already starting"); return false }
            starting = true
        }

        try {
            lastError = ""
            lastInjectorOutput = ""

            if (!prepareRootEnvironment()) {
                lastError = "ROOT denied: ${lastError.ifBlank { "unknown" }}"
                Log.e(TAG, lastError)
                return false
            }

            // Buffer 链路修复候选：保留 PROC/QBC Hook、流关联、跳板与原函数调用方式。
            // 不切换全局 gralloc 属性；共享帧使用固定容量映射，避免切换视频后新旧 inode 分离。
            if (!nativeInit(pendingW, pendingH)) {
                lastError = "nativeInit(${pendingW}x${pendingH}) failed"
                Log.e(TAG, lastError)
                return false
            }

            applyDisplayTransform()
            // 首帧预热与 cameraserver 重启/注入并行，enabled=0 时只准备完整虚拟帧，
            // 不向旧 Hook 开放替换；注入成功后不再重新启动解码任务。
            pendingVideoPath?.let { path ->
                decodeJob = scope.launch { decodeVideoLoop(path) }
            }

            // ★ 重启 cameraserver（processCaptureResult hook 需要全新 cameraserver）
            val restartOut = runSuCaptureMulti(
                "killall cameraserver 2>/dev/null || kill \$(pidof cameraserver 2>/dev/null) 2>/dev/null; " +
                        "sleep 2; echo camsrv_pid=\$(pidof cameraserver 2>/dev/null)"
            )
            Log.i(TAG, "restart cameraserver: $restartOut")

            // 清空旧日志
            runSuCaptureMulti("rm -f $HOOK_LOG_PATH; touch $HOOK_LOG_PATH; chmod 666 $HOOK_LOG_PATH")

            val ok = runInjector()
            if (!ok) {
                lastError = "runInjector failed: $lastInjectorOutput"
                nativeSetEnabled(false)
                cancelDecodeJob(1500)
                nativeDestroy()
                return false
            }

            val pidMatch = Regex("pid=(\\d+)").find(lastInjectorOutput)
            lastInjectedPid = pidMatch?.groupValues?.get(1)?.toIntOrNull() ?: -1

            nativeSetEnabled(true)
            vcamActive = true
            current = this

            Log.i(TAG, "VCam started shm=${pendingW}x${pendingH} (NV12) pid=$lastInjectedPid")
            return true
        } finally {
            starting = false
        }
    }

    fun stop() {
        synchronized(this) {
            if (stopping) { Log.w(TAG, "Already stopping"); return }
            stopping = true
        }
        try {
            nativeSetEnabled(false)
            cancelDecodeJob(1500)
            vcamActive = false
            nativeDestroy()
            if (current === this) current = null
            Log.i(TAG, "VCam stopped")
        } finally {
            stopping = false
        }
    }

    private fun applyDisplayTransform() {
        val transform = displayTransform
        nativeSetMirror(transform.mirror)
        nativeSetRotation(transform.rotation)
        Log.i(TAG, "display transform auto=$autoRotate metadata=$metadataRotation " +
                "effective=${transform.rotation} mirror=${transform.mirror}")
    }

    fun setAutoRotate(enabled: Boolean) {
        if (enabled) {
            prefs.edit().putBoolean("PlayAutoRotate", true).apply()
        } else {
            val current = displayTransform
            prefs.edit()
                .putInt("PlayAngle", current.rotation)
                .putBoolean("PlayMirror", current.mirror)
                .putBoolean("PlayAutoRotate", false)
                .apply()
        }
        applyDisplayTransform()
    }

    fun setMirror(enabled: Boolean) {
        prefs.edit()
            .putBoolean("PlayAutoRotate", false)
            .putBoolean("PlayMirror", enabled)
            .apply()
        applyDisplayTransform()
    }

    fun setRotation(degrees: Int) {
        val valid = normalizeDisplayRotation(degrees)
        prefs.edit()
            .putBoolean("PlayAutoRotate", false)
            .putInt("PlayAngle", valid)
            .apply()
        applyDisplayTransform()
    }

    fun rotateBy90(): Int {
        val next = if (displayRotation >= 270) 0 else displayRotation + 90
        setRotation(next)
        return next
    }

    private fun cancelDecodeJob(timeoutMs: Long) {
        val job = decodeJob
        decodeJob = null
        if (job == null) return
        try {
            kotlinx.coroutines.runBlocking { withTimeout(timeoutMs) { job.cancelAndJoin() } }
        } catch (e: Exception) {
            Log.w(TAG, "decodeJob cancel timeout: ${e.message}")
        }
    }

    fun startVideoFile(path: String) {
        cancelDecodeJob(1000)
        stopSource()
        nativeClearFrame()
        pendingVideoPath = path
        metadataRotation = 0
        val (w, h) = probeVideoSize(path)
        if (w > 0 && h > 0) {
            pendingW = w
            pendingH = h
            Log.i(TAG, "probe video size = ${w}x${h}")
        } else {
            Log.w(TAG, "probe failed, fallback ${DEFAULT_W}x${DEFAULT_H}")
        }
        currentSource = Source.VIDEO_FILE
        if (vcamActive) decodeJob = scope.launch { decodeVideoLoop(path) }
    }

    fun startRtmp(url: String): Boolean {
        stopSource()
        currentSource = Source.RTMP
        Log.e(TAG, "RTMP frame grab NOT implemented: $url")
        return false
    }

    fun stopSource() {
        decodeJob?.cancel()
        decodeJob = null
        try { mediaPlayer?.stop(); mediaPlayer?.release() } catch (_: Exception) {}
        mediaPlayer = null
        pendingVideoPath = null
        currentSource = Source.NONE
    }

    private fun probeVideoSize(path: String): Pair<Int, Int> {
        val ex = MediaExtractor()
        return try {
            ex.setDataSource(path)
            for (i in 0 until ex.trackCount) {
                val f = ex.getTrackFormat(i)
                if (f.getString(MediaFormat.KEY_MIME)?.startsWith("video/") == true) {
                    val w = f.getInteger(MediaFormat.KEY_WIDTH)
                    val h = f.getInteger(MediaFormat.KEY_HEIGHT)
                    // 元数据旋转不再提前交换共享帧尺寸；它与用户方向统一在 Hook
                    // 的显示坐标映射中只应用一次，避免双重旋转。
                    return w to h
                }
            }
            0 to 0
        } catch (_: Exception) { 0 to 0 } finally { ex.release() }
    }

    private suspend fun decodeVideoLoop(path: String) {
        val controller = DecodeLoopController()
        while (currentCoroutineContext().isActive) {
            try {
                val end = decodeVideoOnce(path, controller)
                val delayMs = controller.onPassFinished(end)
                if (end == DecodePassEnd.END_OF_STREAM) {
                    Log.i(TAG, "★ LOOP_REWIND loop=${controller.completedLoops} sameSession=0 " +
                            "flush=0 rebuild=MediaExtractor+MediaCodec lastFrame=retained")
                }
                Log.i(TAG, "decode session ended=$end rebuild=MediaExtractor+MediaCodec " +
                        "completedLoops=${controller.completedLoops} lastFrame=retained")
                if (!currentCoroutineContext().isActive) break
                if (delayMs > 0) delay(delayMs)
            } catch (e: CancellationException) { break }
            catch (e: Exception) { Log.e(TAG, "Decode error: ${e.message}"); delay(2000) }
        }
        Log.i(TAG, "decodeVideoLoop exited")
    }

    private suspend fun decodeVideoOnce(path: String, controller: DecodeLoopController): DecodePassEnd {
        val extractor = MediaExtractor()
        extractor.setDataSource(path)

        var videoTrack = -1
        var videoFormat: MediaFormat? = null
        for (i in 0 until extractor.trackCount) {
            val fmt = extractor.getTrackFormat(i)
            if (fmt.getString(MediaFormat.KEY_MIME)?.startsWith("video/") == true) {
                videoTrack = i; videoFormat = fmt; break
            }
        }
        if (videoTrack < 0 || videoFormat == null) {
            extractor.release()
            return DecodePassEnd.NO_VIDEO
        }

        extractor.selectTrack(videoTrack)
        val mime = videoFormat.getString(MediaFormat.KEY_MIME)!!
        val srcW = videoFormat.getInteger(MediaFormat.KEY_WIDTH)
        val srcH = videoFormat.getInteger(MediaFormat.KEY_HEIGHT)
        metadataRotation = try {
            normalizeDisplayRotation(videoFormat.getInteger(MediaFormat.KEY_ROTATION))
        } catch (_: Exception) { 0 }
        applyDisplayTransform()
        var colorStandard = colorMetadata(videoFormat, MediaFormat.KEY_COLOR_STANDARD, 0)
        var colorRange = colorMetadata(videoFormat, MediaFormat.KEY_COLOR_RANGE, 0)
        Log.i(TAG, "decodeVideoOnce: src=${srcW}x${srcH} metadataRotation=$metadataRotation " +
                "effectiveRotation=$displayRotation mirror=$displayMirror color=$colorStandard/$colorRange")

        val decoder = try {
            MediaCodec.createDecoderByType(mime).also {
                it.configure(videoFormat, null, null, 0); it.start()
            }
        } catch (e: Exception) {
            Log.e(TAG, "decoder init failed ($mime): ${e.message}")
            extractor.release()
            return DecodePassEnd.DECODER_INIT_FAILED
        }

        val info = MediaCodec.BufferInfo()
        var inputDone = false
        var frameW = srcW; var frameH = srcH
        var stride = srcW; var sliceH = srcH
        var colorFmt = MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420SemiPlanar
        val loopClock = DecodeLoopClock()
        var lastOutputMs = System.currentTimeMillis()
        var writeFailLogged = 0
        var imageFallbackLogged = 0
        var publishedInLoop = 0

        try {
            while (currentCoroutineContext().isActive) {
                if (!inputDone) {
                    val inIdx = decoder.dequeueInputBuffer(5_000)
                    if (inIdx >= 0) {
                        val inBuf = decoder.getInputBuffer(inIdx)!!
                        inBuf.clear()
                        val size = extractor.readSampleData(inBuf, 0)
                        if (size < 0) {
                            decoder.queueInputBuffer(inIdx, 0, 0, 0, MediaCodec.BUFFER_FLAG_END_OF_STREAM)
                            inputDone = true
                        } else {
                            decoder.queueInputBuffer(inIdx, 0, size, extractor.sampleTime, 0)
                            extractor.advance()
                        }
                    }
                }

                val outIdx = decoder.dequeueOutputBuffer(info, 5_000)
                when {
                    outIdx == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED -> {
                        val fmt = decoder.outputFormat
                        frameW = fmt.getInteger(MediaFormat.KEY_WIDTH)
                        frameH = fmt.getInteger(MediaFormat.KEY_HEIGHT)
                        stride = try { fmt.getInteger(MediaFormat.KEY_STRIDE) } catch (_: Exception) { frameW }
                        sliceH = try { fmt.getInteger(MediaFormat.KEY_SLICE_HEIGHT) } catch (_: Exception) { frameH }
                        colorFmt = try { fmt.getInteger(MediaFormat.KEY_COLOR_FORMAT) } catch (_: Exception) {
                            MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420SemiPlanar
                        }
                        colorStandard = colorMetadata(
                            fmt, MediaFormat.KEY_COLOR_STANDARD, colorStandard
                        )
                        colorRange = colorMetadata(fmt, MediaFormat.KEY_COLOR_RANGE, colorRange)
                        Log.i(
                            TAG,
                            "decoder output ${frameW}x${frameH} stride=$stride slice=$sliceH " +
                                    "colorFmt=0x${Integer.toHexString(colorFmt)} color=$colorStandard/$colorRange"
                        )
                    }

                    outIdx >= 0 -> {
                        val isEos = (info.flags and MediaCodec.BUFFER_FLAG_END_OF_STREAM) != 0
                        val ptsUs = info.presentationTimeUs
                        var image: Image? = null
                        try {
                            // 空 EOS 只表示流结束，不能把旧输出 Buffer 再发布一次。
                            // 带有效数据的最后一帧仍正常转换和发布。
                            if (info.size > 0) {
                                if (!isEos) {
                                    val delayMs = loopClock.delayMillisForFrame(ptsUs, System.nanoTime())
                                    if (delayMs > 0L) delay(delayMs)
                                }
                                var nv12: ByteArray? = null
                                var outW = frameW
                                var outH = frameH

                                // Image 路径能取得每个 Cb/Cr 平面的真实步长。
                                image = try { decoder.getOutputImage(outIdx) } catch (_: Exception) { null }
                                if (image != null) {
                                    outW = image!!.width
                                    outH = image!!.height
                                    nv12 = imageToNv12(image!!)
                                } else if (imageFallbackLogged++ < 5) {
                                    Log.w(TAG, "getOutputImage returned null, fallback for this frame")
                                }
                                if (nv12 == null) {
                                    val outBuf = decoder.getOutputBuffer(outIdx)
                                    if (outBuf != null && frameW > 0 && frameH > 0) {
                                        // getOutputBuffer 已设置本帧有效数据窗口，不能重置到 0。
                                        nv12 = yuv2nv12(outBuf, frameW, frameH, stride, sliceH, colorFmt)
                                        outW = frameW
                                        outH = frameH
                                    }
                                }
                                // 元数据角度已经在 displayTransform 中合成，不能在这里
                                // 再做一次像素旋转。Hook 对最终角度只应用一次。
                                if (nv12 != null && outW > 0 && outH > 0) {
                                    val ok = nativeWriteFrameYUV(
                                        nv12, outW, outH, colorStandard, colorRange
                                    )
                                    if (ok) {
                                        val publishedSeq = nativeGetWriteSeq()
                                        publishedInLoop++
                                        if (publishedInLoop == 1 || publishedInLoop % 120 == 0) {
                                            Log.i(TAG, "★ LOOP_FRAME loop=${controller.completedLoops} " +
                                                    "frameInLoop=$publishedInLoop seq=$publishedSeq " +
                                                    "ptsUs=$ptsUs size=${outW}x$outH")
                                        }
                                    } else if (writeFailLogged < 5) {
                                        Log.e(TAG, "nativeWriteFrameYUV FAILED frame=${outW}x${outH}")
                                        writeFailLogged++
                                    }
                                }
                            }
                        } finally {
                            // getOutputImage 与 releaseOutputBuffer 是两层不同所有权：
                            // 先关闭 Image 归还底层引用，再释放 codec 输出索引。
                            runCatching { image?.close() }
                            decoder.releaseOutputBuffer(outIdx, false)
                        }
                        lastOutputMs = System.currentTimeMillis()
                        if (isEos) {
                            // Image 与输出索引已在 finally 中完整归还。现在退出本 pass，
                            // 由外层重新创建 decoder/extractor；最后完整虚拟帧保持发布，
                            // 不 flush 厂商 codec，也不清空共享帧或退回真实相机。
                            return DecodePassEnd.END_OF_STREAM
                        }
                    }

                    else -> {
                        if (System.currentTimeMillis() - lastOutputMs > 3000) {
                            Log.w(TAG, "watchdog timeout, rebuilding decoder")
                            return DecodePassEnd.WATCHDOG_TIMEOUT
                        }
                    }
                }
            }
        } finally {
            runCatching { decoder.stop(); decoder.release() }
            extractor.release()
        }
        return DecodePassEnd.CANCELLED
    }

    private var layoutLogged = false
    private var conversionErrorLogged = 0

    private fun logConversionError(site: String, error: Exception) {
        if (conversionErrorLogged++ < 8) {
            Log.e(TAG, "$site rejected incomplete frame: ${error.javaClass.simpleName}: ${error.message}")
        }
    }

    private fun imageToNv12(image: Image): ByteArray? {
        return try {
            val w = image.width; val h = image.height
            val planes = image.planes
            if (planes.size < 3) throw IllegalArgumentException("Image plane count=${planes.size}")
            val yP = planes[0]; val uP = planes[1]; val vP = planes[2]
            if (!layoutLogged) {
                layoutLogged = true
                Log.i(TAG, "★ IMG layout w=${w} h=${h} | Y(RS=${yP.rowStride} PS=${yP.pixelStride}) U(RS=${uP.rowStride} PS=${uP.pixelStride}) V(RS=${vP.rowStride} PS=${vP.pixelStride})")
            }
            Nv12FrameConverter.fromPlanes(
                w, h,
                Nv12FrameConverter.Plane(yP.buffer, yP.rowStride, yP.pixelStride),
                Nv12FrameConverter.Plane(uP.buffer, uP.rowStride, uP.pixelStride),
                Nv12FrameConverter.Plane(vP.buffer, vP.rowStride, vP.pixelStride)
            )
        } catch (e: Exception) {
            // 不再返回全零或半张 NV12；调用方只有在完整转换成功后才发布。
            logConversionError("imageToNv12", e)
            null
        }
    }

    private fun yuv2nv12(buf: ByteBuffer, w: Int, h: Int, stride: Int, sliceH: Int, colorFmt: Int): ByteArray? {
        return try {
            Nv12FrameConverter.fromCodecBuffer(buf, w, h, stride, sliceH, colorFmt)
        } catch (e: Exception) {
            // 未识别的厂商格式、短输出和非法 stride 均不得按 NV12 猜测读取。
            logConversionError("yuv2nv12", e)
            null
        }
    }

    data class SeqSnapshot(val write: Int, val read: Int, val vcamActive: Boolean)

    fun snapshot(): SeqSnapshot {
        val w = runCatching { nativeGetWriteSeq() }.getOrDefault(-1)
        val r = runCatching { nativeGetReadSeq() }.getOrDefault(-1)
        return SeqSnapshot(w, r, vcamActive)
    }

    fun diagnose(): String = buildString {
        append("① su + selinux:\n")
            .append(runSuCaptureMulti("id; cat /sys/fs/selinux/enforce 2>/dev/null"))
        append("\n\n② shm 可写:\n")
            .append(runSuCaptureMulti("touch $SHM_PATH && echo WRITE_OK || echo WRITE_FAIL"))
        append("\n\n③ 上一步错误:\n")
            .append(lastError.ifBlank { "(无)" })
    }

    fun deepDiagnose(): String = buildString {
        append("─── 最后错误 ───\n").append(lastError.ifBlank { "(无)" })
        append("\n\n─── injector 输出 ───\n").append(lastInjectorOutput.ifBlank { "(无)" })

        // ★ 崩溃判定目标 cameraserver
        append("\n\n─── 崩溃判定 / hook 加载 ───\n")
        val pidCheck = runSuCaptureMulti(
            "echo in_pid=$lastInjectedPid; " +
            "P=\$(pidof cameraserver); echo cur_pid=\$P; " +
            "FP=\$(echo \$P | awk '{print \$1}'); " +
            "grep -i vcam /proc/\$FP/maps 2>/dev/null | head -3 || echo NOT_LOADED"
        )
        append(pidCheck)

        val curPids = Regex("cur_pid=(.*)").find(pidCheck)?.groupValues?.get(1)
            ?.trim()?.split(" ")?.filter { it.isNotBlank() } ?: emptyList()
        val crashed = lastInjectedPid > 0 &&
                curPids.none { it.toIntOrNull() == lastInjectedPid }
        if (crashed) append("\n★★★ cameraserver 已崩溃重启\n")
        else if (lastInjectedPid <= 0) append("\n(未记录注入 pid)\n")
        else append("\ncameraserver 未崩溃\n")

        append("\n\n─── hook 文件日志 ───\n")
        append(runSuCaptureMulti(
            "echo LINES: \$(wc -l < $HOOK_LOG_PATH 2>/dev/null); " +
            "echo '--- HEAD(30) ---'; head -30 $HOOK_LOG_PATH 2>/dev/null; " +
            "echo '--- TAIL(30) ---'; tail -30 $HOOK_LOG_PATH 2>/dev/null; " +
            "echo '--- TAIL(300) ---'; tail -300 $HOOK_LOG_PATH 2>/dev/null"
        ))

        append("\n\n─── STREAM / BUFFER 路由证据 ───\n")
        append(runSuCaptureMulti(
            "grep -E 'CFG_STREAM|STREAM_RUNTIME_RECOVERY|STREAM_BUFFER_RESULT|stream-mismatch|" +
            "PROC|ProcCap|processCaptureResult|RBC_|QBC_|JPEG_|planes=|lock fail|return=false|" +
            "snapshot failed|skip fmt|START pid|DONE' $HOOK_LOG_PATH 2>/dev/null | tail -180"
        ))

        append("\n\n─── Camera client / session / stream（真机 dumpsys）───\n")
        append(runSuCaptureMulti(
            "dumpsys media.camera 2>/dev/null | tail -350"
        ))

        append("\n\n─── Surface 列表（用于消费者归属）───\n")
        append(runSuCaptureMulti(
            "dumpsys SurfaceFlinger --list 2>/dev/null | tail -200"
        ))

        append("\n\n─── logcat vcam_* (grep) ───\n")
        append(runSuCaptureMulti(
            "logcat -d 2>/dev/null | grep -iE " +
            "'vcam_hook|vcam_injector|vcam_jni|PAC|★DR|" +
            "★ \\[PROC\\]|ProcCap|processCaptureResult|" +
            "AHB layout|frame replaced|not aligned|target=0|LOOP_REWIND|LOOP_FRAME|" +
            "decode session ended' " +
            "| tail -200"
        ))

        append("\n\n─── crash buffer (tail 15) ───\n")
        append(runSuCaptureMulti("logcat -b crash -d 2>/dev/null | tail -15"))

        append("\n\n─── tombstone 列表 + 最新 head 60 ───\n")
        append(runSuCaptureMulti(
            "ls -lt /data/tombstones/ 2>/dev/null | head -5; " +
            "echo '=== LATEST TOMBSTONE (head 60) ==='; " +
            "T=\$(ls -t /data/tombstones/tombstone_* 2>/dev/null | grep -v '\\.pb\$' | head -1); " +
            "if [ -n \"\$T\" ]; then head -60 \"\$T\" 2>/dev/null; else echo NONE; fi"
        ))

        append("\n\n─── 关键文件 / page_size ───\n")
        append(runSuCaptureMulti(
            "ls -liZ $SHM_PATH $HOOK_TMP_PATH $INJECTOR_TMP_PATH $HOOK_LOG_PATH 2>/dev/null; " +
            "echo PAGE_SIZE=\$(getconf PAGE_SIZE 2>/dev/null || echo unknown)"
        ))
    }

    private fun runSuCapture(cmd: String): String = try {
        val p = ProcessBuilder("su", "-c", cmd).redirectErrorStream(true).start()
        val out = p.inputStream.bufferedReader().readText().trim().replace("\n", " | ")
        val code = p.waitFor()
        "[rc=$code] ${out.ifBlank { "(empty)" }}"
    } catch (e: Exception) { "EXCEPTION: ${e.message}" }

    private fun runSuCaptureMulti(cmd: String): String = try {
        val p = ProcessBuilder("su", "-c", cmd).redirectErrorStream(true).start()
        val out = p.inputStream.bufferedReader().readText().trim()
        val code = p.waitFor()
        "[rc=$code]\n${out.ifBlank { "(empty)" }}"
    } catch (e: Exception) { "EXCEPTION: ${e.message}" }

    private fun prepareRootEnvironment(): Boolean {
        try {
            val p = ProcessBuilder("su", "-c", "id").redirectErrorStream(true).start()
            val out = p.inputStream.bufferedReader().readText().trim()
            val code = p.waitFor()
            Log.i(TAG, "root check: rc=$code out=$out")
            if (code != 0 || !out.contains("uid=0")) {
                lastError = "ROOT DENIED (rc=$code): $out"
                return false
            }
        } catch (e: Exception) {
            lastError = "su exec failed: ${e.message}"
            return false
        }

        val sh = File(context.filesDir, "vcam_setup.sh")
        sh.writeText(
            """
            #!/system/bin/sh
            setenforce 0 2>/dev/null
            mkdir -p /data/local/tmp 2>/dev/null
            chmod 777 /data/local/tmp 2>/dev/null
            touch $HOOK_LOG_PATH 2>/dev/null
            chmod 666 $HOOK_LOG_PATH 2>/dev/null
            echo SETUP_DONE
            """.trimIndent()
        )

        return try {
            val p = ProcessBuilder("su", "-c", "sh ${sh.absolutePath}")
                .redirectErrorStream(true).start()
            val out = p.inputStream.bufferedReader().readText().trim()
            val code = p.waitFor()
            Log.i(TAG, "setup rc=$code out=$out")
            code == 0 && out.contains("SETUP_DONE")
        } catch (e: Exception) {
            Log.e(TAG, "setup ex: ${e.message}")
            false
        }
    }

    private fun runInjector(): Boolean {
        val nativeDir = File(context.applicationInfo.nativeLibraryDir)

        var injectorSrc: File? = null
        for (name in listOf("libvcam_injector.so", "vcam_injector", "libvcam_injector")) {
            val f = File(nativeDir, name)
            if (f.exists() && f.length() > 0) { injectorSrc = f; break }
        }
        if (injectorSrc == null) {
            lastInjectorOutput = "libvcam_injector.so not found in nativeLibraryDir (${nativeDir.absolutePath})"
            return false
        }
        val hookSrc = File(nativeDir, "libvcam_hook.so")
        if (!hookSrc.exists()) {
            lastInjectorOutput = "libvcam_hook.so missing in ${nativeDir.absolutePath}"
            return false
        }

        val sh = File(context.filesDir, "vcam_inject.sh")
        sh.writeText(
            """
            #!/system/bin/sh
            setenforce 0 2>/dev/null
            rm -f "$INJECTOR_TMP_PATH" "$HOOK_TMP_PATH" 2>/dev/null
            cp "${injectorSrc.absolutePath}" "$INJECTOR_TMP_PATH" || exit 11
            cp "${hookSrc.absolutePath}" "$HOOK_TMP_PATH" || exit 12
            chmod 755 "$INJECTOR_TMP_PATH" "$HOOK_TMP_PATH"
            chown root:root "$INJECTOR_TMP_PATH" "$HOOK_TMP_PATH" 2>/dev/null
            chcon u:object_r:system_file:s0 "$INJECTOR_TMP_PATH" "$HOOK_TMP_PATH" 2>/dev/null
            PIDS=${'$'}(pidof cameraserver 2>/dev/null)
            if [ -z "${'$'}PIDS" ]; then echo "ERROR: cameraserver not found"; exit 1; fi
            OK=0
            for PID in ${'$'}PIDS; do
                echo "injecting cameraserver pid=${'$'}PID"
                "$INJECTOR_TMP_PATH" "$HOOK_TMP_PATH" "${'$'}PID"
                RC=${'$'}?
                echo "inject_rc=${'$'}RC pid=${'$'}PID"
                if [ "${'$'}RC" = "0" ]; then OK=1; fi
            done
            if [ "${'$'}OK" = "0" ]; then echo "ERROR: all inject attempts failed"; exit 2; fi
            echo INJECT_DONE
            """.trimIndent()
        )

        return try {
            val p = ProcessBuilder("su", "-c", "sh ${sh.absolutePath}")
                .redirectErrorStream(true).start()
            val out = p.inputStream.bufferedReader().readText().trim()
            val code = p.waitFor()
            lastInjectorOutput = "[rc=$code] $out"
            Log.i(TAG, "injector rc=$code out=$out")
            code == 0 && out.contains("INJECT_DONE")
        } catch (e: Exception) {
            lastInjectorOutput = "injector ex: ${e.message}"
            Log.e(TAG, lastInjectorOutput)
            false
        }
    }
}
