package com.nvshen.chmp4

import java.nio.ByteBuffer

/**
 * 严格转换完整 NV12 帧。
 *
 * 所有平面读取都先检查最后一个必需样本；短 Buffer、重叠行或非法尺寸直接失败，
 * 不允许把全零或只转换了一半的数组交给共享内存发布层。
 */
internal object Nv12FrameConverter {

    data class Plane(
        val buffer: ByteBuffer,
        val rowStride: Int,
        val pixelStride: Int
    )

    private fun nv12Size(width: Int, height: Int): Int {
        require(width > 0 && height > 0) { "invalid dimensions ${width}x${height}" }
        require((width and 1) == 0 && (height and 1) == 0) {
            "NV12 requires even dimensions ${width}x${height}"
        }
        val bytes = width.toLong() * height.toLong() * 3L / 2L
        require(bytes <= Int.MAX_VALUE) { "NV12 frame is too large: $bytes" }
        return bytes.toInt()
    }

    private fun checkPlane(plane: Plane, rows: Int, samples: Int, name: String) {
        require(rows > 0 && samples > 0) { "$name has empty range" }
        require(plane.pixelStride > 0) { "$name pixelStride=${plane.pixelStride}" }
        val minRowBytes = (samples - 1).toLong() * plane.pixelStride + 1L
        require(plane.rowStride.toLong() >= minRowBytes) {
            "$name rowStride=${plane.rowStride}, need>=$minRowBytes"
        }
        val last = (rows - 1).toLong() * plane.rowStride +
                (samples - 1).toLong() * plane.pixelStride
        require(last < plane.buffer.limit().toLong()) {
            "$name truncated: last=$last limit=${plane.buffer.limit()}"
        }
    }

    private fun readRow(src: ByteBuffer, offset: Int, dst: ByteArray, dstOffset: Int, length: Int) {
        src.position(offset)
        src.get(dst, dstOffset, length)
    }

    fun fromPlanes(width: Int, height: Int, y: Plane, u: Plane, v: Plane): ByteArray {
        val outSize = nv12Size(width, height)
        val out = ByteArray(outSize)
        val ySize = width * height
        val chromaW = width / 2
        val chromaH = height / 2

        checkPlane(y, height, width, "Y")
        checkPlane(u, chromaH, chromaW, "U")
        checkPlane(v, chromaH, chromaW, "V")

        val yb = y.buffer.duplicate()
        if (y.pixelStride == 1) {
            for (row in 0 until height) {
                readRow(yb, row * y.rowStride, out, row * width, width)
            }
        } else {
            for (row in 0 until height) {
                val srcRow = row * y.rowStride
                val dstRow = row * width
                for (col in 0 until width) {
                    out[dstRow + col] = yb.get(srcRow + col * y.pixelStride)
                }
            }
        }

        val ub = u.buffer.duplicate()
        val vb = v.buffer.duplicate()
        when {
            u.pixelStride == 1 && v.pixelStride == 1 -> {
                val uRow = ByteArray(chromaW)
                val vRow = ByteArray(chromaW)
                for (row in 0 until chromaH) {
                    readRow(ub, row * u.rowStride, uRow, 0, chromaW)
                    readRow(vb, row * v.rowStride, vRow, 0, chromaW)
                    val dstBase = ySize + row * width
                    for (col in 0 until chromaW) {
                        out[dstBase + col * 2] = uRow[col]
                        out[dstBase + col * 2 + 1] = vRow[col]
                    }
                }
            }

            u.pixelStride == 2 && v.pixelStride == 2 -> {
                // 只读取每行最后一个实际需要的样本。NV12 的 V 平面常比 U 平面少一个字节，
                // 不能为了凑成 uw*2 而把合法的 V 平面误判为短帧，也不能静默丢弃末列。
                val rowBytes = (chromaW - 1) * 2 + 1
                val uRow = ByteArray(rowBytes)
                val vRow = ByteArray(rowBytes)
                for (row in 0 until chromaH) {
                    readRow(ub, row * u.rowStride, uRow, 0, rowBytes)
                    readRow(vb, row * v.rowStride, vRow, 0, rowBytes)
                    val dstBase = ySize + row * width
                    for (col in 0 until chromaW) {
                        out[dstBase + col * 2] = uRow[col * 2]
                        out[dstBase + col * 2 + 1] = vRow[col * 2]
                    }
                }
            }

            else -> {
                for (row in 0 until chromaH) {
                    val uRowBase = row * u.rowStride
                    val vRowBase = row * v.rowStride
                    val dstBase = ySize + row * width
                    for (col in 0 until chromaW) {
                        out[dstBase + col * 2] = ub.get(uRowBase + col * u.pixelStride)
                        out[dstBase + col * 2 + 1] = vb.get(vRowBase + col * v.pixelStride)
                    }
                }
            }
        }
        return out
    }

    /**
     * 从 Codec 当前 position 到 limit 的有效数据窗口读取；不会把 position 重置到 0。
     */
    fun fromCodecBuffer(
        buffer: ByteBuffer,
        width: Int,
        height: Int,
        stride: Int,
        sliceHeight: Int,
        colorFormat: Int
    ): ByteArray {
        // Android MediaCodecInfo.CodecCapabilities 的稳定数值；此处不依赖 Android，
        // 以便同一生产转换代码可在主机单元测试中执行。
        val planar = when (colorFormat) {
            21 -> true   // COLOR_FormatYUV420Planar
            12 -> false  // COLOR_FormatYUV420SemiPlanar
            else -> throw IllegalArgumentException(
                "unsupported Codec colorFmt=0x${Integer.toHexString(colorFormat)}"
            )
        }
        val outSize = nv12Size(width, height)
        require(stride >= width) { "stride=$stride width=$width" }
        require(sliceHeight >= height) { "sliceHeight=$sliceHeight height=$height" }

        val src = buffer.duplicate().slice()
        val srcLimit = src.limit().toLong()
        val out = ByteArray(outSize)
        val ySize = width * height

        fun checkedCopy(srcOffset: Long, dstOffset: Int, length: Int, name: String) {
            require(srcOffset >= 0 && length >= 0 && srcOffset + length <= srcLimit) {
                "$name outside codec data: offset=$srcOffset length=$length limit=$srcLimit"
            }
            readRow(src, srcOffset.toInt(), out, dstOffset, length)
        }

        for (row in 0 until height) {
            checkedCopy(row.toLong() * stride, row * width, width, "Y row $row")
        }

        val chromaW = width / 2
        val chromaH = height / 2
        if (planar) {
            val uvStride = stride / 2
            require(uvStride >= chromaW) { "planar uvStride=$uvStride chromaW=$chromaW" }
            val uBase = stride.toLong() * sliceHeight
            val vBase = uBase + uvStride.toLong() * (sliceHeight / 2)
            val uRow = ByteArray(chromaW)
            val vRow = ByteArray(chromaW)
            for (row in 0 until chromaH) {
                val uPos = uBase + row.toLong() * uvStride
                val vPos = vBase + row.toLong() * uvStride
                require(uPos + chromaW <= srcLimit && vPos + chromaW <= srcLimit) {
                    "planar chroma row $row outside codec data: limit=$srcLimit"
                }
                src.position(uPos.toInt()); src.get(uRow, 0, chromaW)
                src.position(vPos.toInt()); src.get(vRow, 0, chromaW)
                val dstBase = ySize + row * width
                for (col in 0 until chromaW) {
                    out[dstBase + col * 2] = uRow[col]
                    out[dstBase + col * 2 + 1] = vRow[col]
                }
            }
        } else {
            val uvBase = stride.toLong() * sliceHeight
            for (row in 0 until chromaH) {
                checkedCopy(uvBase + row.toLong() * stride, ySize + row * width, width, "UV row $row")
            }
        }
        return out
    }
}
