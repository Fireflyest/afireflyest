#include "math3d.h"
#include "gfx.h" // For screen center
#include "arm_math.h"   // arm_sin_f32/arm_cos_f32 — QuatFromAxisAngle + RotateX/Y/Z


static inline int round_to_int(float v) {
    return (int)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

void Math3D_Project(Point3D* p, float focalLength, float cameraZ) {
    float scale = focalLength / (p->z + cameraZ);
    p->x = round_to_int(p->x * scale) + OLED_WIDTH / 2;
    p->y = round_to_int(p->y * scale) + OLED_HEIGHT / 2;
}

void Math3D_QuatRotateVector(Vector3D* v, Quaternion* q) {
    // t = 2 * cross(q_vec, v)
    float tx = 2.0f * (q->y * v->z - q->z * v->y);
    float ty = 2.0f * (q->z * v->x - q->x * v->z);
    float tz = 2.0f * (q->x * v->y - q->y * v->x);
    // v' = v + q.w * t + cross(q_vec, t)
    float cx = q->y * tz - q->z * ty;
    float cy = q->z * tx - q->x * tz;
    float cz = q->x * ty - q->y * tx;
    v->x = v->x + q->w * tx + cx;
    v->y = v->y + q->w * ty + cy;
    v->z = v->z + q->w * tz + cz;
}

/* ── 以下 4 个在 spatial_math 中无等价实现 (那边只有欧拉角路径),
 *    属预留原语, 勿删: 轴角路径与单轴旋转是 3D 渲染/控制律的基础 ── */

// convenience: build quaternion from axis-angle (axis must be normalized)
Quaternion Math3D_QuatFromAxisAngle(Vector3D axis, float angle) {
    float s = arm_sin_f32(angle * 0.5f);
    Quaternion q;
    q.w = arm_cos_f32(angle * 0.5f);
    q.x = axis.x * s;
    q.y = axis.y * s;
    q.z = axis.z * s;
    return q;
}

Point3D Math3D_RotateX(Point3D p, float angle) {
    Point3D newP;
    float c = arm_cos_f32(angle);
    float s = arm_sin_f32(angle);
    newP.x = p.x;
    newP.y = p.y * c - p.z * s;
    newP.z = p.y * s + p.z * c;
    return newP;
}

Point3D Math3D_RotateY(Point3D p, float angle) {
    Point3D newP;
    float c = arm_cos_f32(angle);
    float s = arm_sin_f32(angle);
    newP.x = p.x * c + p.z * s;
    newP.y = p.y;
    newP.z = -p.x * s + p.z * c;
    return newP;
}

Point3D Math3D_RotateZ(Point3D p, float angle) {
    Point3D newP;
    float c = arm_cos_f32(angle);
    float s = arm_sin_f32(angle);
    newP.x = p.x * c - p.y * s;
    newP.y = p.x * s + p.y * c;
    newP.z = p.z;
    return newP;
}


