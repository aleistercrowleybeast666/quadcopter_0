#ifndef __NANO_MATH_H
#define __NANO_MATH_H

#include <stdbool.h>

typedef struct { float x, y, z; } NanoVector3;
typedef struct { float w, x, y, z; } NanoQuaternion;
typedef struct { float m[3][3]; } NanoMatrix3;

typedef enum {
    NANO_MATH_OK, NANO_MATH_INVALID, NANO_MATH_SINGULAR
} NanoMathResult;

bool Vector_IsFinite(NanoVector3 a);
NanoVector3 Vector_Add(NanoVector3 a, NanoVector3 b);
NanoVector3 Vector_Subtract(NanoVector3 a, NanoVector3 b);
NanoVector3 Vector_Scale(NanoVector3 a, float scale);
float Vector_Dot(NanoVector3 a, NanoVector3 b);
NanoVector3 Vector_Cross(NanoVector3 a, NanoVector3 b);
float Vector_Norm(NanoVector3 a);
NanoMatrix3 Matrix_FromCrossProduct(NanoVector3 a);
NanoVector3 Matrix_MultiplyVector(const NanoMatrix3 *m, NanoVector3 a);
NanoMathResult Matrix_Solve(const NanoMatrix3 *m, NanoVector3 b, NanoVector3 *x);
NanoQuaternion Quaternion_Multiply(NanoQuaternion a, NanoQuaternion b);
NanoQuaternion Quaternion_Conjugate(NanoQuaternion q);
NanoMathResult Quaternion_Normalize(NanoQuaternion *q);
bool Quaternion_IsUnit(NanoQuaternion q);
NanoQuaternion Quaternion_FromRotationVector(NanoVector3 delta_rad);
NanoQuaternion Quaternion_FromEuler(NanoVector3 roll_pitch_yaw_rad);
NanoVector3 Quaternion_ToEuler(NanoQuaternion q);
NanoVector3 Quaternion_Rotate(NanoQuaternion unit_q, NanoVector3 a);
NanoMatrix3 Quaternion_ToMatrix(NanoQuaternion unit_q);

#endif
