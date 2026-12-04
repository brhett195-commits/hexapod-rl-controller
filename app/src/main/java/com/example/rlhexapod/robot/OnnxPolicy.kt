package com.example.rlhexapod.robot

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import java.io.Closeable
import java.nio.ByteBuffer
import java.nio.ByteOrder

/** policy.onnx. One session and one input buffer, reused every tick from one thread. */
class OnnxPolicy(model: ByteArray, obsSize: Int) : Policy, Closeable {
    private val env = OrtEnvironment.getEnvironment()
    private val session = OrtSession.SessionOptions().use { options ->
        options.setIntraOpNumThreads(1)
        options.setInterOpNumThreads(1)
        env.createSession(model, options)
    }
    private val inputBuffer = ByteBuffer.allocateDirect(obsSize * Float.SIZE_BYTES).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val inputTensor = OnnxTensor.createTensor(env, inputBuffer, longArrayOf(1, obsSize.toLong()))
    private val inputs = mapOf(session.inputNames.first() to inputTensor)

    override fun run(obs: FloatArray, action: FloatArray) {
        inputBuffer.rewind()
        inputBuffer.put(obs)
        session.run(inputs).use { result ->
            val output = (result.get(0) as OnnxTensor).floatBuffer
            output.get(action)
        }
    }

    override fun close() {
        inputTensor.close()
        session.close()
    }
}
