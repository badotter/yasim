#include "Math.hpp"

namespace yasim {

// 3D vector operations
void Math::set3(const float* v, float* dst) {
    dst[0] = v[0]; dst[1] = v[1]; dst[2] = v[2];
}

void Math::add3(const float* a, const float* b, float* dst) {
    dst[0] = a[0] + b[0];
    dst[1] = a[1] + b[1]; 
    dst[2] = a[2] + b[2];
}

void Math::sub3(const float* a, const float* b, float* dst) {
    dst[0] = a[0] - b[0];
    dst[1] = a[1] - b[1];
    dst[2] = a[2] - b[2];
}

void Math::mul3(float scalar, const float* v, float* dst) {
    dst[0] = scalar * v[0];
    dst[1] = scalar * v[1];
    dst[2] = scalar * v[2];
}

float Math::mag3(const float* v) {
    return sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

float Math::dot3(const float* a, const float* b) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

void Math::cross3(const float* a, const float* b, float* dst) {
    dst[0] = a[1]*b[2] - a[2]*b[1];
    dst[1] = a[2]*b[0] - a[0]*b[2];
    dst[2] = a[0]*b[1] - a[1]*b[0];
}

void Math::unit3(const float* v, float* dst) {
    float mag = mag3(v);
    if(mag > 1e-8f) {
        dst[0] = v[0] / mag;
        dst[1] = v[1] / mag;
        dst[2] = v[2] / mag;
    } else {
        dst[0] = dst[1] = dst[2] = 0.0f;
    }
}

// 3x3 matrix operations  
void Math::identity33(float* mat) {
    mat[0] = 1; mat[1] = 0; mat[2] = 0;
    mat[3] = 0; mat[4] = 1; mat[5] = 0;
    mat[6] = 0; mat[7] = 0; mat[8] = 1;
}

void Math::transpose33(const float* src, float* dst) {
    dst[0] = src[0]; dst[1] = src[3]; dst[2] = src[6];
    dst[3] = src[1]; dst[4] = src[4]; dst[5] = src[7];
    dst[6] = src[2]; dst[7] = src[5]; dst[8] = src[8];
}

void Math::vmul33(const float* mat, const float* vec, float* dst) {
    dst[0] = mat[0]*vec[0] + mat[1]*vec[1] + mat[2]*vec[2];
    dst[1] = mat[3]*vec[0] + mat[4]*vec[1] + mat[5]*vec[2];
    dst[2] = mat[6]*vec[0] + mat[7]*vec[1] + mat[8]*vec[2];
}

void Math::mmul33(const float* a, const float* b, float* dst) {
    dst[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    dst[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    dst[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    
    dst[3] = a[3]*b[0] + a[4]*b[3] + a[5]*b[6];
    dst[4] = a[3]*b[1] + a[4]*b[4] + a[5]*b[7];
    dst[5] = a[3]*b[2] + a[4]*b[5] + a[5]*b[8];
    
    dst[6] = a[6]*b[0] + a[7]*b[3] + a[8]*b[6];
    dst[7] = a[6]*b[1] + a[7]*b[4] + a[8]*b[7];
    dst[8] = a[6]*b[2] + a[7]*b[5] + a[8]*b[8];
}

void Math::euler2matrix(float roll, float pitch, float yaw, float* mat) {
    float cr = cos(roll),  sr = sin(roll);
    float cp = cos(pitch), sp = sin(pitch);
    float cy = cos(yaw),   sy = sin(yaw);
    
    // Combined rotation: Rz(yaw) * Ry(pitch) * Rx(roll)
    mat[0] = cy*cp;
    mat[1] = cy*sp*sr - sy*cr;
    mat[2] = cy*sp*cr + sy*sr;
    
    mat[3] = sy*cp;
    mat[4] = sy*sp*sr + cy*cr;
    mat[5] = sy*sp*cr - cy*sr;
    
    mat[6] = -sp;
    mat[7] = cp*sr;
    mat[8] = cp*cr;
}

void Math::matrix2euler(const float* mat, float* roll, float* pitch, float* yaw) {
    *pitch = asin(-mat[6]);
    
    if(cos(*pitch) > 1e-6f) {
        *roll = atan2(mat[7], mat[8]);
        *yaw = atan2(mat[3], mat[0]);
    } else {
        // Gimbal lock case
        *roll = atan2(-mat[5], mat[4]);
        *yaw = 0.0f;
    }
}

// =======================
// Add this implementation to Math.cpp:
// =======================

void Math::invert33_sym(const float* m, float* out) {
    // Compute the inverse as the adjoint matrix times 1/(det M).
    // For a symmetric matrix, we can optimize many calculations.
    
    // Calculate determinant
    float det = m[0] * (m[4]*m[8] - m[5]*m[7]) -
                m[1] * (m[1]*m[8] - m[2]*m[7]) +
                m[2] * (m[1]*m[5] - m[2]*m[4]);
    
    if (abs(det) < 1e-10f) {
        // Matrix is singular, set to identity as fallback
        identity33(out);
        return;
    }
    
    float inv_det = 1.0f / det;
    
    // Calculate the adjoint matrix (cofactor matrix transposed)
    // For symmetric matrix: m[1]=m[3], m[2]=m[6], m[5]=m[7]
    out[0] = (m[4]*m[8] - m[5]*m[5]) * inv_det;
    out[1] = (m[2]*m[5] - m[1]*m[8]) * inv_det;
    out[2] = (m[1]*m[5] - m[2]*m[4]) * inv_det;
    out[3] = out[1]; // symmetric
    out[4] = (m[0]*m[8] - m[2]*m[2]) * inv_det;
    out[5] = (m[1]*m[2] - m[0]*m[5]) * inv_det;
    out[6] = out[2]; // symmetric
    out[7] = out[5]; // symmetric
    out[8] = (m[0]*m[4] - m[1]*m[1]) * inv_det;
}

}; // namespace yasim