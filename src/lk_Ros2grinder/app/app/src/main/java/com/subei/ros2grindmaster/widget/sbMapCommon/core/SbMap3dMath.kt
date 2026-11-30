package com.subei.ros2grindmaster.widget.sbMapCommon.core

import kotlin.math.*

/**
 * 纯软件 3D 数学库 — 不依赖任何第三方 3D 引擎
 * 共享组件：sbMapGl / sbMapCanvas 均引用此实现。
 */

data class Vec3(val x: Float, val y: Float, val z: Float) {
    companion object {
        val ZERO = Vec3(0f, 0f, 0f)
        val UP = Vec3(0f, 1f, 0f)
        fun lerp(a: Vec3, b: Vec3, t: Float) = Vec3(
            a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t
        )
    }
    operator fun plus(v: Vec3) = Vec3(x + v.x, y + v.y, z + v.z)
    operator fun minus(v: Vec3) = Vec3(x - v.x, y - v.y, z - v.z)
    operator fun times(s: Float) = Vec3(x * s, y * s, z * s)
    operator fun div(s: Float) = Vec3(x / s, y / s, z / s)
    fun dot(v: Vec3) = x * v.x + y * v.y + z * v.z
    fun cross(v: Vec3) = Vec3(y * v.z - z * v.y, z * v.x - x * v.z, x * v.y - y * v.x)
    fun length() = sqrt(x * x + y * y + z * z)
    fun lengthSq() = x * x + y * y + z * z
    fun normalize(): Vec3 {
        val l = length()
        return if (l > 1e-7f) Vec3(x / l, y / l, z / l) else ZERO
    }
    fun negate() = Vec3(-x, -y, -z)
}

/** 投影后的2D屏幕点，带深度 */
data class ProjPt(val x: Float, val y: Float, val depth: Float = 0f)

/** 4×4 列主序矩阵（与 OpenGL 一致） */
class Mat4(private val m: FloatArray = FloatArray(16)) {

    operator fun get(row: Int, col: Int) = m[col * 4 + row]
    operator fun set(row: Int, col: Int, v: Float) { m[col * 4 + row] = v }

    fun data(): FloatArray = m

    operator fun times(other: Mat4): Mat4 {
        val r = FloatArray(16)
        for (i in 0..3) for (j in 0..3) {
            var s = 0f
            for (k in 0..3) s += m[k * 4 + i] * other.m[j * 4 + k]
            r[j * 4 + i] = s
        }
        return Mat4(r)
    }

    /** 变换点 (x,y,z,1) → 投影后 (x/w, y/w, z/w) */
    fun project(p: Vec3): Vec3 {
        val x = m[0]*p.x + m[4]*p.y + m[8]*p.z  + m[12]
        val y = m[1]*p.x + m[5]*p.y + m[9]*p.z  + m[13]
        val z = m[2]*p.x + m[6]*p.y + m[10]*p.z + m[14]
        val w = m[3]*p.x + m[7]*p.y + m[11]*p.z + m[15]
        val iw = if (abs(w) > 1e-7f) 1f / w else 1e7f
        return Vec3(x * iw, y * iw, z * iw)
    }

    /** 分配友好的投影：把世界点 (px,py,pz) 投影为 NDC 写入 out[off..off+2]，避免每顶点 new Vec3 */
    fun projectInto(px: Float, py: Float, pz: Float, out: FloatArray, off: Int) {
        val x = m[0]*px + m[4]*py + m[8]*pz  + m[12]
        val y = m[1]*px + m[5]*py + m[9]*pz  + m[13]
        val z = m[2]*px + m[6]*py + m[10]*pz + m[14]
        val w = m[3]*px + m[7]*py + m[11]*pz + m[15]
        val iw = if (abs(w) > 1e-7f) 1f / w else 1e7f
        out[off] = x * iw; out[off + 1] = y * iw; out[off + 2] = z * iw
    }

    /** 变换方向 (x,y,z,0) — 平移分量不影响 */
    fun transformDir(d: Vec3): Vec3 {
        val x = m[0]*d.x + m[4]*d.y + m[8]*d.z
        val y = m[1]*d.x + m[5]*d.y + m[9]*d.z
        val z = m[2]*d.x + m[6]*d.y + m[10]*d.z
        return Vec3(x, y, z)
    }

    companion object {
        fun identity() = Mat4().apply {
            m[0]=1f; m[5]=1f; m[10]=1f; m[15]=1f
        }

        /** 透视投影矩阵 */
        fun perspective(fovYDeg: Float, aspect: Float, near: Float, far: Float): Mat4 {
            val f = 1f / tan(Math.toRadians(fovYDeg.toDouble()).toFloat() / 2f)
            val r = Mat4()
            r.m[0] = f / aspect
            r.m[5] = f
            r.m[10] = (far + near) / (near - far)
            r.m[11] = -1f
            r.m[14] = (2f * far * near) / (near - far)
            r.m[15] = 0f
            return r
        }

        /** 正交投影（用于固定 UI） */
        fun ortho(left: Float, right: Float, bottom: Float, top: Float, near: Float, far: Float): Mat4 {
            val r = Mat4()
            r.m[0] = 2f / (right - left)
            r.m[5] = 2f / (top - bottom)
            r.m[10] = -2f / (far - near)
            r.m[12] = -(right + left) / (right - left)
            r.m[13] = -(top + bottom) / (top - bottom)
            r.m[14] = -(far + near) / (far - near)
            r.m[15] = 1f
            return r
        }

        /** lookAt 视图矩阵 */
        fun lookAt(eye: Vec3, target: Vec3, up: Vec3): Mat4 {
            val f = (target - eye).normalize()
            val s = f.cross(up).normalize()
            val u = s.cross(f)
            val r = Mat4()
            r.m[0]=s.x; r.m[4]=s.y; r.m[8]=s.z;  r.m[12]=-s.dot(eye)
            r.m[1]=u.x; r.m[5]=u.y; r.m[9]=u.z;  r.m[13]=-u.dot(eye)
            r.m[2]=-f.x; r.m[6]=-f.y; r.m[10]=-f.z; r.m[14]=f.dot(eye)
            r.m[3]=0f;   r.m[7]=0f;   r.m[11]=0f;   r.m[15]=1f
            return r
        }

        fun translation(x: Float, y: Float, z: Float) = Mat4().apply {
            m[0]=1f; m[5]=1f; m[10]=1f; m[15]=1f
            m[12]=x; m[13]=y; m[14]=z
        }

        fun scale(sx: Float, sy: Float, sz: Float) = Mat4().apply {
            m[0]=sx; m[5]=sy; m[10]=sz; m[15]=1f
        }

        fun rotationY(rad: Float): Mat4 {
            val c=cos(rad); val s=sin(rad)
            val r = Mat4()
            r.m[0]=c; r.m[2]=-s; r.m[5]=1f; r.m[8]=s; r.m[10]=c; r.m[15]=1f
            return r
        }

        fun rotationX(rad: Float): Mat4 {
            val c=cos(rad); val s=sin(rad)
            val r = Mat4()
            r.m[0]=1f; r.m[5]=c; r.m[6]=-s; r.m[9]=s; r.m[10]=c; r.m[15]=1f
            return r
        }
    }
}

/**
 * 3D 轨道相机
 * 坐标系: X=东, Y=上, Z=北（世界Y轴对应地图北向）
 */
class Camera3D {
    /** 相机到目标的距离（米） */
    var distance = 20f
    /** 水平旋转角（弧度，绕Y轴） */
    var yaw = -PI.toFloat() / 4f
    /** 俯仰角（弧度，0=水平，PI/2=正上方） */
    var pitch = 0.9f
    /** 注视目标的世界坐标（地面投影） */
    var targetX = 0f
    var targetZ = 0f

    /** 相机世界位置 */
    fun eye(): Vec3 {
        val ex = targetX + distance * cos(pitch) * sin(yaw)
        val ey = distance * sin(pitch)
        val ez = targetZ + distance * cos(pitch) * cos(yaw)
        return Vec3(ex, ey, ez)
    }

    fun target() = Vec3(targetX, 0f, targetZ)

    /** 视图矩阵 */
    fun viewMatrix() = Mat4.lookAt(eye(), target(), Vec3.UP)

    /** 便捷：构建 ViewProjection */
    fun buildViewProjection(aspect: Float, tanHalfFov: Float): Mat4 {
        val proj = Mat4.perspective(65f, aspect, 0.1f, 160f)
        return proj * viewMatrix()
    }

    /** 获取相机前向量的水平投影 */
    fun forwardXZ(): Vec3 {
        val f = target() - eye()
        return Vec3(f.x, 0f, f.z).normalize()
    }

    /** 获取相机右向量的水平投影 */
    fun rightXZ(): Vec3 {
        val f = forwardXZ()
        return Vec3(f.z, 0f, -f.x).normalize()
    }

    companion object {
        const val MIN_DIST = 2f
        const val MAX_DIST = 80f
        /** 最小俯仰角（约 17°），防止相机贴近地面形成平视 */
        const val MIN_PITCH = 0.3f
        const val MAX_PITCH = PI.toFloat() / 2f - 0.05f
    }
}

/** 屏幕视口 — 把 NDC(-1..1) 映射到屏幕像素 */
data class Viewport(val x: Float, val y: Float, val w: Float, val h: Float) {
    val aspect: Float get() = w / h.coerceAtLeast(1f)

    constructor(w: Int, h: Int) : this(0f, 0f, w.toFloat(), h.toFloat())

    /** NDC → 屏幕像素 */
    fun project(v: Vec3): ProjPt {
        val sx = x + (v.x * 0.5f + 0.5f) * w
        val sy = y + (0.5f - v.y * 0.5f) * h // Y flip
        return ProjPt(sx, sy, v.z)
    }

    /** 分配友好的 NDC→屏幕投影，写入 out[off..off+2] = (sx, sy, depth) */
    fun projectInto(nx: Float, ny: Float, nz: Float, out: FloatArray, off: Int) {
        out[off] = x + (nx * 0.5f + 0.5f) * w
        out[off + 1] = y + (0.5f - ny * 0.5f) * h
        out[off + 2] = nz
    }
}
