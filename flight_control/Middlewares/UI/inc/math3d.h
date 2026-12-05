#ifndef __MATH3D_H
#define __MATH3D_H

typedef struct {
    float x, y, z;
} Point3D;

typedef struct {
    float x, y, z;
} Vector3D;

typedef struct {
    float m[4][4];
} Matrix4x4;

typedef struct { float w, x, y, z; } Quaternion;


#define FOCAL_LENGTH_DEFAULT 64.0f
#define CAMERA_Z_DEFAULT    100.0f

/* 仅保留 UI 渲染实际调用的两个函数 (gfx.c / navigator.c)。
 * 四元数/向量的通用运算统一用 Algorithm/spatial_math.h 的 Spatial_* —— 
 * 这里原本还有一套 Math3D_Quat* 实现, 与 Spatial_* 功能重复且全部无人调用, 已删除。 */

// Project 3D point to 2D screen coordinates
// focalLength: Distance from eye to screen (e.g., 64)
// cameraZ: Distance from camera to object center (e.g., 100)
void Math3D_Project(Point3D* p, float focalLength, float cameraZ);

// Fast rotate vector p by quaternion q (uses optimized cross-product form)
void Math3D_QuatRotateVector(Vector3D* v, Quaternion* q);

/* 预留原语 (spatial_math 无等价实现): 轴角路径 + 单轴旋转 */
Quaternion Math3D_QuatFromAxisAngle(Vector3D axis, float angle);
Point3D Math3D_RotateX(Point3D p, float angle);
Point3D Math3D_RotateY(Point3D p, float angle);
Point3D Math3D_RotateZ(Point3D p, float angle);

#endif /* __MATH3D_H */
