#pragma once
#include "types.h"

namespace fc {
float vec_norm(const Vec3& v);                  // sqrt(dot(v, v))

Vec3 mat_vec(const Mat3& A, const Vec3& v);     // A * v matrix-vector multiplication
Mat3 mat_mul(const Mat3& A, const Mat3& B);     // A * B matrix-matrix multiplication
Mat3 transpose(const Mat3& A);                  // A^T (= A^-1 for rotations) transpose of a matrix

Quat quat_mul(const Quat& a, const Quat& b);    // Hamilton product a (x) b
Quat quat_conj(const Quat& q);                  // (w, -x, -y, -z)
Quat quat_normalize(const Quat& q);             // unit length; identity if ~0


Mat3 quat_to_R(const Quat& q);

}  // namespace fc