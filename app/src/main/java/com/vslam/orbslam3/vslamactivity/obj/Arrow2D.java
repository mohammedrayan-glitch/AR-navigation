package com.vslam.orbslam3.vslamactivity.obj;

import android.opengl.GLES20;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;

public class Arrow2D {

    private FloatBuffer vertexBuffer;
    private int program;
    private final int vertexCount;

    private static final String VERTEX_SHADER =
            "uniform mat4 uMatrix;" +
                    "attribute vec4 vPosition;" +
                    "void main() {" +
                    "  gl_Position = uMatrix * vPosition;" +
                    "}";

    private static final String FRAGMENT_SHADER =
            "precision mediump float;" +
                    "uniform vec4 vColor;" +
                    "void main() {" +
                    "  gl_FragColor = vColor;" +
                    "}";

    public Arrow2D() {
        float[] triangles = {
                // tip triangle
                0f, 0.3f, 0f,   -0.2f, 0f, 0f,    0.2f, 0f, 0f,
                // body rectangle (two triangles)
                -0.08f, 0f, 0f,  -0.08f, -0.25f, 0f,  0.08f, -0.25f, 0f,
                -0.08f, 0f, 0f,   0.08f, -0.25f, 0f,  0.08f, 0f, 0f
        };

        vertexCount = triangles.length / 3;

        ByteBuffer bb = ByteBuffer.allocateDirect(triangles.length * 4);
        bb.order(ByteOrder.nativeOrder());
        vertexBuffer = bb.asFloatBuffer();
        vertexBuffer.put(triangles);
        vertexBuffer.position(0);

        int vertexShader = loadShader(GLES20.GL_VERTEX_SHADER, VERTEX_SHADER);
        int fragmentShader = loadShader(GLES20.GL_FRAGMENT_SHADER, FRAGMENT_SHADER);

        program = GLES20.glCreateProgram();
        GLES20.glAttachShader(program, vertexShader);
        GLES20.glAttachShader(program, fragmentShader);
        GLES20.glLinkProgram(program);
    }

    private int loadShader(int type, String code) {
        int shader = GLES20.glCreateShader(type);
        GLES20.glShaderSource(shader, code);
        GLES20.glCompileShader(shader);
        return shader;
    }

    public void draw(float angleDegrees, float[] colorRGBA) {
        GLES20.glUseProgram(program);

        int positionHandle = GLES20.glGetAttribLocation(program, "vPosition");
        int colorHandle = GLES20.glGetUniformLocation(program, "vColor");
        int matrixHandle = GLES20.glGetUniformLocation(program, "uMatrix");

        GLES20.glEnableVertexAttribArray(positionHandle);
        GLES20.glVertexAttribPointer(positionHandle, 3, GLES20.GL_FLOAT, false, 0, vertexBuffer);

        GLES20.glUniform4fv(colorHandle, 1, colorRGBA, 0);

        float rad = (float) Math.toRadians(-angleDegrees);
        float cos = (float) Math.cos(rad);
        float sin = (float) Math.sin(rad);
        float[] matrix = {
                cos, -sin, 0, 0,
                sin,  cos, 0, 0,
                0,    0,   1, 0,
                0,    0,   0, 1
        };
        GLES20.glUniformMatrix4fv(matrixHandle, 1, false, matrix, 0);

        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, vertexCount);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);

        GLES20.glDisableVertexAttribArray(positionHandle);
    }
}