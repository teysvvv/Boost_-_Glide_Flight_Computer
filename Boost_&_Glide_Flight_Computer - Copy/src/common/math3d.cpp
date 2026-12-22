#include "math3d.h"
#include <math.h>

namespace fc {

// ---- Vector helper ------------------------------------------------

float vec_norm(const Vec3& v) {
    return sqrtf(dot(v, v));
}

// ---- Matrix operations --------------------------------------------

//multiply matrix by vector: (A v)_i = sum_j A[i][j] * v_j
Vec3 mat_vec(const Mat3& A, const Vec3& v) {
    return Vec3(
        A.m[0][0] * v.x + A.m[0][1] * v.y + A.m[0][2] * v.z,
        A.m[1][0] * v.x + A.m[1][1] * v.y + A.m[1][2] * v.z,
        A.m[2][0] * v.x + A.m[2][1] * v.y + A.m[2][2] * v.z);
}

// multiply matrices: (A B)[i][j] = sum_k A[i][k] * B[k][j]
Mat3 mat_mul(const Mat3& A, const Mat3& B) {
    Mat3 C;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 3; ++k) {
                s += A.m[i][k] * B.m[k][j];
            }
            C.m[i][j] = s;
        }
    }
    return C;
}
//transpose of a matrix: (A^T)[i][j] = A[j][i]
Mat3 transpose(const Mat3& A) {
    Mat3 T;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            T.m[i][j] = A.m[j][i];
        }
    }
    return T;
}

// ---- Quaternion operations ----------------------------------------

// Hamilton product a (x) b multiplication of quaternions: (a w, a x, a y, a z) * (b w, b x, b y, b z)
Quat quat_mul(const Quat& a, const Quat& b) {
    return Quat(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w);
}

// Inverse rotation for a unit quaternion
Quat quat_conj(const Quat& q) {
    return Quat(q.w, -q.x, -q.y, -q.z);
}

Quat quat_normalize(const Quat& q) {
    const float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 < 1e-12f) {
        return Quat();  // degenerate input: return identity, avoid divide by zero
    }
    const float inv = 1.0f / sqrtf(n2);
    return Quat(q.w * inv, q.x * inv, q.y * inv, q.z * inv);
}

// Rotation matrix for a UNIT quaternion (w, x, y, z)
Mat3 quat_to_R(const Quat& q) {
    const float w = q.w, x = q.x, y = q.y, z = q.z;

    Mat3 R;
    R.m[0][0] = 1.0f - 2.0f * (y * y + z * z);
    R.m[0][1] = 2.0f * (x * y - w * z);
    R.m[0][2] = 2.0f * (x * z + w * y);

    R.m[1][0] = 2.0f * (x * y + w * z);
    R.m[1][1] = 1.0f - 2.0f * (x * x + z * z);
    R.m[1][2] = 2.0f * (y * z - w * x);

    R.m[2][0] = 2.0f * (x * z - w * y);
    R.m[2][1] = 2.0f * (y * z + w * x);
    R.m[2][2] = 1.0f - 2.0f * (x * x + y * y);
    return R;
}

}  // namespace fc