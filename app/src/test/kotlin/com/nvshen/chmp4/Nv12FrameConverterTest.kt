package com.nvshen.chmp4

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import java.nio.ByteBuffer

class Nv12FrameConverterTest {

    private fun expectedNv12(width: Int, height: Int): ByteArray =
        ByteArray(width * height * 3 / 2) { ((it * 37 + 19) and 0xFF).toByte() }

    private fun plane(
        expected: ByteArray,
        srcOffset: Int,
        width: Int,
        height: Int,
        rowStride: Int,
        pixelStride: Int
    ): Nv12FrameConverter.Plane {
        val last = (height - 1) * rowStride + (width - 1) * pixelStride
        val bytes = ByteArray(last + 1) { 0x55 }
        for (row in 0 until height) {
            for (col in 0 until width) {
                bytes[row * rowStride + col * pixelStride] =
                    expected[srcOffset + row * width + col]
            }
        }
        return Nv12FrameConverter.Plane(ByteBuffer.wrap(bytes), rowStride, pixelStride)
    }

    @Test
    fun planarImage_independentStrides_isCompleteNv12() {
        val w = 8
        val h = 6
        val expected = expectedNv12(w, h)
        val y = plane(expected, 0, w, h, 10, 1)
        val compactU = ByteArray(w * h / 4) { ((it * 13 + 40) and 0xFF).toByte() }
        val compactV = ByteArray(w * h / 4) { ((it * 17 + 90) and 0xFF).toByte() }
        val expectedPlanar = expected.copyOf()
        for (i in compactU.indices) {
            expectedPlanar[w * h + i * 2] = compactU[i]
            expectedPlanar[w * h + i * 2 + 1] = compactV[i]
        }
        val compactUPlane = plane(compactU, 0, w / 2, h / 2, 6, 1)
        val compactVPlane = plane(compactV, 0, w / 2, h / 2, 5, 1)

        val actual = Nv12FrameConverter.fromPlanes(w, h, y, compactUPlane, compactVPlane)
        assertArrayEquals(expectedPlanar, actual)
        assertEquals(0, y.buffer.position())
        assertEquals(0, compactUPlane.buffer.position())
        assertEquals(0, compactVPlane.buffer.position())
    }

    @Test
    fun semiPlanarImage_vBufferOneByteShorter_keepsLastChromaColumn() {
        val w = 8
        val h = 4
        val expected = expectedNv12(w, h)
        val y = plane(expected, 0, w, h, 8, 1)
        val uv = ByteArray(w * h / 2)
        for (row in 0 until h / 2) {
            for (col in 0 until w) {
                uv[row * w + col] = expected[w * h + row * w + col]
            }
        }
        val uBuffer = ByteBuffer.wrap(uv)
        val vBuffer = ByteBuffer.wrap(uv, 1, uv.size - 1).slice()

        val actual = Nv12FrameConverter.fromPlanes(
            w, h, y,
            Nv12FrameConverter.Plane(uBuffer, 8, 2),
            Nv12FrameConverter.Plane(vBuffer, 8, 2)
        )
        assertArrayEquals(expected, actual)
    }

    @Test
    fun nonUnitPixelStrides_useExactSampleAddresses() {
        val w = 4
        val h = 2
        val yBytes = ByteArray(w * h) { (30 + it).toByte() }
        val uBytes = byteArrayOf(70, 90)
        val vBytes = byteArrayOf(150.toByte(), 170.toByte())
        val expected = ByteArray(w * h * 3 / 2)
        yBytes.copyInto(expected)
        for (i in uBytes.indices) {
            expected[w * h + i * 2] = uBytes[i]
            expected[w * h + i * 2 + 1] = vBytes[i]
        }

        val actual = Nv12FrameConverter.fromPlanes(
            w, h,
            plane(yBytes, 0, w, h, 13, 3),
            plane(uBytes, 0, 2, 1, 7, 3),
            plane(vBytes, 0, 2, 1, 5, 2)
        )
        assertArrayEquals(expected, actual)
    }

    @Test
    fun truncatedImagePlanes_areRejectedInsteadOfReturningPartialFrame() {
        val w = 8
        val h = 6
        val validY = Nv12FrameConverter.Plane(ByteBuffer.allocate(w * h), 8, 1)
        val validU = Nv12FrameConverter.Plane(ByteBuffer.allocate(w * h / 4), 4, 1)
        val validV = Nv12FrameConverter.Plane(ByteBuffer.allocate(w * h / 4), 4, 1)
        val shortV = Nv12FrameConverter.Plane(ByteBuffer.allocate(w * h / 4 - 1), 4, 1)

        assertThrows(IllegalArgumentException::class.java) {
            Nv12FrameConverter.fromPlanes(w, h, validY, validU, shortV)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Nv12FrameConverter.fromPlanes(
                w, h,
                Nv12FrameConverter.Plane(ByteBuffer.allocate(w * h - 1), 8, 1),
                validU, validV
            )
        }
    }

    @Test
    fun codecSemiPlanar_respectsCurrentDataWindow() {
        val w = 8
        val h = 4
        val expected = expectedNv12(w, h)
        val prefix = ByteArray(5) { 0x7F }
        val suffix = ByteArray(3) { 0x33 }
        val wrapped = ByteBuffer.wrap(prefix + expected + suffix)
        wrapped.position(prefix.size)
        wrapped.limit(prefix.size + expected.size)

        val actual = Nv12FrameConverter.fromCodecBuffer(wrapped, w, h, 8, 4, 12)
        assertArrayEquals(expected, actual)
        assertEquals(prefix.size, wrapped.position())
        assertEquals(prefix.size + expected.size, wrapped.limit())
    }

    @Test
    fun codecPlanar_independentPadding_isConverted() {
        val w = 8
        val h = 6
        val stride = 10
        val sliceH = 6
        val uvStride = stride / 2
        val uBase = stride * sliceH
        val vBase = uBase + uvStride * (sliceH / 2)
        val bytes = ByteArray(vBase + uvStride * (h / 2))
        val expected = expectedNv12(w, h)
        for (row in 0 until h) {
            for (col in 0 until w) bytes[row * stride + col] = expected[row * w + col]
        }
        for (row in 0 until h / 2) {
            for (col in 0 until w / 2) {
                bytes[uBase + row * uvStride + col] = expected[w * h + (row * w / 2 + col) * 2]
                bytes[vBase + row * uvStride + col] = expected[w * h + (row * w / 2 + col) * 2 + 1]
            }
        }

        val actual = Nv12FrameConverter.fromCodecBuffer(ByteBuffer.wrap(bytes), w, h, stride, sliceH, 21)
        assertArrayEquals(expected, actual)
    }

    @Test
    fun codecShortUnknownAndOddFrames_areRejected() {
        val short = ByteBuffer.allocate(8 * 4 * 3 / 2 - 1)
        assertThrows(IllegalArgumentException::class.java) {
            Nv12FrameConverter.fromCodecBuffer(short, 8, 4, 8, 4, 12)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Nv12FrameConverter.fromCodecBuffer(ByteBuffer.allocate(48), 8, 4, 8, 4, 0x7F420888)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Nv12FrameConverter.fromCodecBuffer(ByteBuffer.allocate(48), 7, 4, 8, 4, 12)
        }
    }
}

class DecodeLoopClockTest {
    @Test
    fun firstFrameEstablishesPtsOriginAndLaterFramesKeepPacing() {
        val clock = DecodeLoopClock()
        val baseNano = 10_000_000_000L
        assertEquals(0L, clock.delayMillisForFrame(1_000_000L, baseNano))
        assertEquals(33L, clock.delayMillisForFrame(1_033_000L, baseNano))
        assertEquals(0L, clock.delayMillisForFrame(1_033_000L, baseNano + 40_000_000L))
    }

    @Test
    fun lateAndNonMonotonicFramesDoNotSleep() {
        val clock = DecodeLoopClock()
        val baseNano = 20_000_000_000L
        assertEquals(0L, clock.delayMillisForFrame(5_000_000L, baseNano))
        assertEquals(0L, clock.delayMillisForFrame(4_000_000L, baseNano))
        assertEquals(0L, clock.delayMillisForFrame(6_000_000L, baseNano))
    }

    @Test
    fun eosResetStartsIndependentPtsOriginForNextLoop() {
        val clock = DecodeLoopClock()
        assertEquals(0L, clock.delayMillisForFrame(4_000_000L, 8_000_000_000L))
        clock.resetForNextLoop()
        assertEquals(1, clock.completedLoops)

        val nextLoopNano = 20_000_000_000L
        assertEquals(0L, clock.delayMillisForFrame(0L, nextLoopNano))
        assertEquals(33L, clock.delayMillisForFrame(33_000L, nextLoopNano))
    }
}


class DecodeLoopControllerTest {
    @Test
    fun eosRebuildCountsEveryCompletedLoop() {
        val controller = DecodeLoopController()
        assertEquals(30L, controller.onPassFinished(DecodePassEnd.END_OF_STREAM))
        assertEquals(1, controller.completedLoops)
        assertEquals(30L, controller.onPassFinished(DecodePassEnd.END_OF_STREAM))
        assertEquals(2, controller.completedLoops)
    }

    @Test
    fun watchdogRebuildDoesNotCountAsCompletedLoop() {
        val controller = DecodeLoopController()
        assertEquals(200L, controller.onPassFinished(DecodePassEnd.WATCHDOG_TIMEOUT))
        assertEquals(0, controller.completedLoops)
        assertEquals(60L, controller.onPassFinished(DecodePassEnd.REWIND_FAILED))
        assertEquals(0, controller.completedLoops)
        assertEquals(1000L, controller.onPassFinished(DecodePassEnd.DECODER_INIT_FAILED))
        assertEquals(0, controller.completedLoops)
    }

    @Test
    fun inSessionRewindCountsEveryCompletedLoopWithoutRebuild() {
        val controller = DecodeLoopController()
        controller.onLoopCompleted()
        controller.onLoopCompleted()
        assertEquals(2, controller.completedLoops)
    }
}

class DisplayTransformTest {
    @Test
    fun automaticTransformMatchesReferenceMetadataRule() {
        val expected = mapOf(0 to 270, 90 to 180, 180 to 90, 270 to 0)
        for ((metadata, rotation) in expected) {
            val transform = resolveDisplayTransform(true, metadata, 12345, false)
            assertEquals(rotation, transform.rotation)
            assertEquals(true, transform.mirror)
        }
    }

    @Test
    fun manualTransformDoesNotAddMetadataOrImplicitMirror() {
        val transform = resolveDisplayTransform(false, 90, 180, false)
        assertEquals(180, transform.rotation)
        assertEquals(false, transform.mirror)
        assertEquals(0, normalizeDisplayRotation(45))
        assertEquals(270, normalizeDisplayRotation(-90))
    }
}
