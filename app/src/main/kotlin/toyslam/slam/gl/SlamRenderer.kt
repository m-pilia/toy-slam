package toyslam.slam.gl

import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.util.Log
import toyslam.slam.Native
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

private const val VERTEX_SHADER = """#version 300 es
layout(location = 0) in vec3 position;
uniform mat4 mvp;
uniform vec4 color;
uniform float pointSize;
// > 0: colour points by height over this z range.
uniform vec2 heightRange;
out vec4 vColor;
void main() {
    gl_Position = mvp * vec4(position, 1.0);
    gl_PointSize = pointSize;
    if (heightRange.y > heightRange.x) {
        float h = clamp((position.z - heightRange.x) / (heightRange.y - heightRange.x), 0.0, 1.0);
        vColor = vec4(mix(vec3(0.2, 0.4, 1.0), vec3(1.0, 0.85, 0.2), h) * color.rgb, color.a);
    } else {
        vColor = color;
    }
}
"""

private const val FRAGMENT_SHADER = """#version 300 es
precision mediump float;
in vec4 vColor;
out vec4 fragColor;
void main() {
    fragColor = vColor;
}
"""

// Vertices per layer (xyz each), in Native.LAYER_* order.
private val LAYER_CAPACITY = intArrayOf(400_000, 100_000, 100_000, 4_000, 4_000)
private const val GRID_HALF_EXTENT = 20
private const val FRUSTUM_DEPTH = 0.3f

/** Draws the SLAM layers from [Native.fill3d]; GL thread only, except [camera]. */
class SlamRenderer(val camera: OrbitCamera) : GLSurfaceView.Renderer {
    private var program = 0
    private var mvpLocation = 0
    private var colorLocation = 0
    private var pointSizeLocation = 0
    private var heightRangeLocation = 0
    private val layerBuffers = LAYER_CAPACITY.map(::floatBuffer)
    private val versions = LongArray(Native.LAYER_COUNT) { -1 }
    private val counts = IntArray(Native.LAYER_COUNT)
    private val uploaded = LongArray(Native.LAYER_COUNT) { -1 }
    private val cameraValues = FloatArray(18)
    private var vbos = IntArray(0)
    private var gridVbo = 0
    private var gridCount = 0
    private var frustumVbo = 0
    private val frustum = floatBuffer(16)
    private val view = FloatArray(16)
    private val projection = FloatArray(16)
    private val viewProjection = FloatArray(16)
    private var aspect = 1f
    var viewHeight = 1
        private set

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        program = buildProgram()
        mvpLocation = GLES30.glGetUniformLocation(program, "mvp")
        colorLocation = GLES30.glGetUniformLocation(program, "color")
        pointSizeLocation = GLES30.glGetUniformLocation(program, "pointSize")
        heightRangeLocation = GLES30.glGetUniformLocation(program, "heightRange")
        val ids = IntArray(Native.LAYER_COUNT + 2)
        GLES30.glGenBuffers(ids.size, ids, 0)
        vbos = ids.copyOf(Native.LAYER_COUNT)
        gridVbo = ids[Native.LAYER_COUNT]
        frustumVbo = ids[Native.LAYER_COUNT + 1]
        uploadGrid()
        // A new context has empty buffers.
        versions.fill(-1)
        uploaded.fill(-1)
        GLES30.glClearColor(0.07f, 0.07f, 0.09f, 1f)
        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES30.glViewport(0, 0, width, height)
        aspect = width.toFloat() / height.coerceAtLeast(1)
        viewHeight = height.coerceAtLeast(1)
    }

    override fun onDrawFrame(gl: GL10?) {
        val hasPose = Native.fill3d(
            versions, counts,
            layerBuffers[0], layerBuffers[1], layerBuffers[2], layerBuffers[3], layerBuffers[4],
            cameraValues,
        )
        for (layer in 0 until Native.LAYER_COUNT) {
            if (uploaded[layer] != versions[layer]) {
                upload(vbos[layer], layerBuffers[layer], counts[layer])
                uploaded[layer] = versions[layer]
            }
        }
        if (hasPose && camera.follow) {
            camera.setTarget(cameraValues[12], cameraValues[13], cameraValues[14])
        }

        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)
        camera.viewMatrix(view)
        camera.projectionMatrix(projection, aspect)
        Matrix.multiplyMM(viewProjection, 0, projection, 0, view, 0)
        GLES30.glUseProgram(program)
        GLES30.glUniformMatrix4fv(mvpLocation, 1, false, viewProjection, 0)

        draw(gridVbo, gridCount, GLES30.GL_LINES, floatArrayOf(0.25f, 0.25f, 0.28f, 1f))
        draw(vbos[Native.LAYER_ODOMETRY], counts[Native.LAYER_ODOMETRY], GLES30.GL_LINES, floatArrayOf(0.55f, 0.55f, 0.55f, 1f))
        draw(vbos[Native.LAYER_CORRECTED], counts[Native.LAYER_CORRECTED], GLES30.GL_LINES, floatArrayOf(0.2f, 0.9f, 0.5f, 1f))
        draw(vbos[Native.LAYER_LOOPS], counts[Native.LAYER_LOOPS], GLES30.GL_LINES, floatArrayOf(1f, 0.2f, 0.2f, 1f))
        draw(
            vbos[Native.LAYER_MAP_POINTS], counts[Native.LAYER_MAP_POINTS], GLES30.GL_POINTS,
            floatArrayOf(0.7f, 0.7f, 0.7f, 1f), pointSize = 3f, heightRange = floatArrayOf(-1f, 2f),
        )
        draw(
            vbos[Native.LAYER_WINDOW_POINTS], counts[Native.LAYER_WINDOW_POINTS], GLES30.GL_POINTS,
            floatArrayOf(1f, 1f, 1f, 1f), pointSize = 6f,
        )
        if (hasPose) {
            buildFrustum()
            upload(frustumVbo, frustum, 16)
            draw(frustumVbo, 16, GLES30.GL_LINES, floatArrayOf(1f, 0.6f, 0.1f, 1f))
        }
    }

    private fun draw(
        vbo: Int,
        count: Int,
        mode: Int,
        color: FloatArray,
        pointSize: Float = 1f,
        heightRange: FloatArray = floatArrayOf(0f, 0f),
    ) {
        if (count == 0) return
        GLES30.glUniform4fv(colorLocation, 1, color, 0)
        GLES30.glUniform1f(pointSizeLocation, pointSize)
        GLES30.glUniform2fv(heightRangeLocation, 1, heightRange, 0)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vbo)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 12, 0)
        GLES30.glDrawArrays(mode, 0, count)
    }

    private fun upload(vbo: Int, buffer: FloatBuffer, vertices: Int) {
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vbo)
        buffer.position(0)
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, vertices * 12, buffer, GLES30.GL_DYNAMIC_DRAW)
    }

    private fun uploadGrid() {
        val lines = (2 * GRID_HALF_EXTENT + 1) * 2 + 3
        val grid = floatBuffer(lines * 2)
        val e = GRID_HALF_EXTENT.toFloat()
        for (i in -GRID_HALF_EXTENT..GRID_HALF_EXTENT) {
            grid.put(floatArrayOf(i.toFloat(), -e, 0f, i.toFloat(), e, 0f, -e, i.toFloat(), 0f, e, i.toFloat(), 0f))
        }
        // World axes, 1 m, slightly above the grid.
        grid.put(floatArrayOf(0f, 0f, 0.01f, 1f, 0f, 0.01f, 0f, 0f, 0.01f, 0f, 1f, 0.01f, 0f, 0f, 0f, 0f, 0f, 1f))
        gridCount = lines * 2
        upload(gridVbo, grid, gridCount)
    }

    /** Camera centre to the four image-plane corners, and the rectangle. */
    private fun buildFrustum() {
        val tx = cameraValues[16] * FRUSTUM_DEPTH
        val ty = cameraValues[17] * FRUSTUM_DEPTH
        val corners = listOf(-tx to -ty, tx to -ty, tx to ty, -tx to ty).map { (x, y) ->
            val local = floatArrayOf(x, y, FRUSTUM_DEPTH, 1f)
            FloatArray(4).also { Matrix.multiplyMV(it, 0, cameraValues, 0, local, 0) }
        }
        val center = floatArrayOf(cameraValues[12], cameraValues[13], cameraValues[14])
        frustum.position(0)
        for (i in 0..3) {
            frustum.put(center)
            frustum.put(corners[i], 0, 3)
        }
        for (i in 0..3) {
            frustum.put(corners[i], 0, 3)
            frustum.put(corners[(i + 1) % 4], 0, 3)
        }
    }

    private fun buildProgram(): Int {
        val program = GLES30.glCreateProgram()
        for ((type, source) in listOf(GLES30.GL_VERTEX_SHADER to VERTEX_SHADER, GLES30.GL_FRAGMENT_SHADER to FRAGMENT_SHADER)) {
            val shader = GLES30.glCreateShader(type)
            GLES30.glShaderSource(shader, source)
            GLES30.glCompileShader(shader)
            val status = IntArray(1)
            GLES30.glGetShaderiv(shader, GLES30.GL_COMPILE_STATUS, status, 0)
            if (status[0] == 0) {
                Log.e(Native.TAG, "shader: ${GLES30.glGetShaderInfoLog(shader)}")
            }
            GLES30.glAttachShader(program, shader)
        }
        GLES30.glLinkProgram(program)
        return program
    }
}

private fun floatBuffer(vertices: Int): FloatBuffer =
    ByteBuffer.allocateDirect(vertices * 12).order(ByteOrder.nativeOrder()).asFloatBuffer()
