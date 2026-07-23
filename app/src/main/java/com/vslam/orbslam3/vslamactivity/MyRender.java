package com.vslam.orbslam3.vslamactivity;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView.Renderer;
import android.util.Log;

import com.vslam.orbslam3.vslamactivity.obj.Ball;
import com.vslam.orbslam3.vslamactivity.obj.Cube;
import com.vslam.orbslam3.vslamactivity.obj.Arrow2D;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

import static android.opengl.GLES20.glClear;
import static android.opengl.GLES20.glClearColor;
import static android.opengl.GLES20.glViewport;

public class MyRender implements Renderer {

    public static boolean flag=false;
    private Context context;

    private static boolean isSelected=true;

    // ---- NAV ARROW STATE ----
    public static volatile boolean showNavArrow = false;
    public static volatile float navArrowAngle = 0f;
    public static volatile float[] navArrowColor = {0f, 1f, 0f, 1f};
    // ---- END NAV ARROW STATE ----

    public MyRender(Context context){
        this.context = context;
    }

    Cube cube;
    Ball ball;
    Arrow2D arrow2D;

    public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        Log.w("MyRender","onSurfaceCreated");
        glClearColor(0f, 0f, 0f, 0f);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glEnable(GLES20.GL_CULL_FACE);
        cube = new Cube(context);
        ball = new Ball(context);
        arrow2D = new Arrow2D();
    }

    public void onSurfaceChanged(GL10 gl, int width, int height) {
        glViewport(0,0,width,height);
    }

    public void onDrawFrame(GL10 gl) {
        glClear( GLES20.GL_DEPTH_BUFFER_BIT | GLES20.GL_COLOR_BUFFER_BIT);

        if (showNavArrow) {
            arrow2D.draw(navArrowAngle, navArrowColor);
        }
    }

    public void handleTouchPress(float normalizedX, float normalizedY) {
        if(Math.abs(normalizedX-MatrixState.x)<=1&&Math.abs(normalizedY-MatrixState.y)<=1)
            isSelected=true;
    }
    public void handleTouchDrag(float normalizedX, float normalizedY) {
        if (isSelected)
        {
            MatrixState.x=normalizedX;
            MatrixState.y=normalizedY;
        }
    }
    public void handleTouchUp(float normalizedX,float normalizedY){
        isSelected=false;
    }
}