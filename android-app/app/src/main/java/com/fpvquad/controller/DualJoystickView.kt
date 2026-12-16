package com.fpvquad.controller

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.View
import kotlin.math.hypot
import kotlin.math.min

class DualJoystickView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    var isThrottleStick: Boolean = false
        set(value) {
            field = value
            resetToIdle()
        }

    var onMoveListener: ((xNorm: Float, yNorm: Float) -> Unit)? = null

    private val basePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#161B22")
        style = Paint.Style.FILL
    }
    private val ringPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#30363D")
        style = Paint.Style.STROKE
        strokeWidth = 4f
    }
    private val crossPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#21262D")
        style = Paint.Style.STROKE
        strokeWidth = 2f
    }
    private val knobPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#2F81F7")
        style = Paint.Style.FILL
    }
    private val knobBorderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#79C0FF")
        style = Paint.Style.STROKE
        strokeWidth = 4f
    }

    private var centerX = 0f
    private var centerY = 0f
    private var maxRadius = 1f
    private var knobRadius = 32f

    private var knobX = 0f
    private var knobY = 0f
    private var throttleNorm = 0f

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        val size = min(w, h).toFloat()
        centerX = w / 2f
        centerY = h / 2f
        knobRadius = size * 0.16f
        maxRadius = (size / 2f) - knobRadius - 8f

        if (isThrottleStick) {
            knobPaint.color = Color.parseColor("#3FB950")
            knobBorderPaint.color = Color.parseColor("#7EE787")
            setKnobFromThrottle(throttleNorm)
        } else {
            knobPaint.color = Color.parseColor("#2F81F7")
            knobBorderPaint.color = Color.parseColor("#79C0FF")
            knobX = centerX
            knobY = centerY
        }
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val baseRadius = maxRadius + knobRadius

        canvas.drawCircle(centerX, centerY, baseRadius, basePaint)
        canvas.drawCircle(centerX, centerY, baseRadius, ringPaint)
        canvas.drawLine(centerX - maxRadius, centerY, centerX + maxRadius, centerY, crossPaint)
        canvas.drawLine(centerX, centerY - maxRadius, centerX, centerY + maxRadius, crossPaint)
        canvas.drawCircle(knobX, knobY, knobRadius, knobPaint)
        canvas.drawCircle(knobX, knobY, knobRadius, knobBorderPaint)
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (!isEnabled) return false
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN,
            MotionEvent.ACTION_POINTER_DOWN,
            MotionEvent.ACTION_MOVE -> {
                val idx = if (event.actionMasked == MotionEvent.ACTION_MOVE) 0 else event.actionIndex
                updateFromTouch(event.getX(idx), event.getY(idx))
                return true
            }
            MotionEvent.ACTION_UP,
            MotionEvent.ACTION_POINTER_UP,
            MotionEvent.ACTION_CANCEL -> {
                releaseStick()
                return true
            }
        }
        return super.onTouchEvent(event)
    }

    private fun updateFromTouch(tx: Float, ty: Float) {
        var dx = tx - centerX
        var dy = ty - centerY
        val dist = hypot(dx, dy)

        if (dist > maxRadius && dist > 0f) {
            dx = (dx / dist) * maxRadius
            dy = (dy / dist) * maxRadius
        }

        knobX = centerX + dx
        knobY = centerY + dy

        val xNorm = (dx / maxRadius).coerceIn(-1f, 1f)

        if (isThrottleStick) {
            throttleNorm = ((-dy + maxRadius) / (2f * maxRadius)).coerceIn(0f, 1f)
            onMoveListener?.invoke(xNorm, throttleNorm)
        } else {
            val yNorm = (-dy / maxRadius).coerceIn(-1f, 1f)
            onMoveListener?.invoke(xNorm, yNorm)
        }

        invalidate()
    }

    private fun releaseStick() {
        if (isThrottleStick) {
            knobX = centerX
            invalidate()
            onMoveListener?.invoke(0f, throttleNorm)
        } else {
            knobX = centerX
            knobY = centerY
            invalidate()
            onMoveListener?.invoke(0f, 0f)
        }
    }

    fun resetToIdle() {
        throttleNorm = 0f
        if (maxRadius > 1f) {
            if (isThrottleStick) {
                setKnobFromThrottle(0f)
            } else {
                knobX = centerX
                knobY = centerY
            }
            invalidate()
        }
        onMoveListener?.invoke(0f, 0f)
    }

    private fun setKnobFromThrottle(norm: Float) {
        val clamped = norm.coerceIn(0f, 1f)
        knobX = centerX
        knobY = centerY + maxRadius - (clamped * 2f * maxRadius)
    }
}
