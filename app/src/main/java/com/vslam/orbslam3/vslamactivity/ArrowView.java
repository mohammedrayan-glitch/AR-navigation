package com.vslam.orbslam3.vslamactivity;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.util.AttributeSet;
import android.view.View;

public class ArrowView extends View {

    private Paint paint;
    private int arrowColor = Color.BLUE;

    public ArrowView(Context context, AttributeSet attrs) {
        super(context, attrs);
        paint = new Paint();
        paint.setStyle(Paint.Style.FILL);
        paint.setAntiAlias(true);
    }

    public void setArrowColor(int color) {
        this.arrowColor = color;
        invalidate();
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);

        int w = getWidth();
        int h = getHeight();

        paint.setColor(arrowColor);

        Path path = new Path();
        // Arrow pointing up, centered in the view
        path.moveTo(w / 2f, 0);              // tip
        path.lineTo(w * 0.8f, h * 0.5f);     // right wing
        path.lineTo(w * 0.6f, h * 0.5f);
        path.lineTo(w * 0.6f, h);            // right base
        path.lineTo(w * 0.4f, h);            // left base
        path.lineTo(w * 0.4f, h * 0.5f);
        path.lineTo(w * 0.2f, h * 0.5f);     // left wing
        path.close();

        canvas.drawPath(path, paint);
    }
}