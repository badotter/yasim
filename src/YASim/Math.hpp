#ifndef _YASIM_MATH_HPP
#define _YASIM_MATH_HPP

#include <cmath>
#include <vector>

namespace yasim {

class Math
{
public:
    // Utility functions
    static inline float clamp(float val, float min, float max) {
        if(val < min) return min;
        if(val > max) return max;
        return val;
    }
    
    static float weightedMean(float x1, float w1, float x2, float w2) {
        return (x1*w1 + x2*w2)/(w1+w2);
    }

    // Polynomial calculation
    static float polynomial(const std::vector<float>& coefficients, float x) {
        float powX = 1.0f; // x^0 = 1
        float result = 0.0f;
        for (const auto& coeff : coefficients) {
            result += coeff * powX;
            powX *= x;
        }
        return result;
    }
    
    // Simple wrappers around library routines
    static inline float abs(float f)  { return (float)::fabs(f); }
    static inline float sqrt(float f) { return (float)::sqrt(f); }
    static inline float ceil(float f) { return (float)::ceil(f); }
    static inline float sin(float f)  { return (float)::sin(f);  }
    static inline float cos(float f)  { return (float)::cos(f);  }
    static inline float tan(float f)  { return (float)::tan(f);  }
    static inline float atan(float f) { return (float)::atan(f); }
    static inline float atan2(float y, float x) { return (float)::atan2(y,x); }
    static inline float asin(float f) { return (float)::asin(f); }
    static inline float acos(float f) { return (float)::acos(f); }
    static inline float exp(float f)  { return (float)::exp(f);  }
    static inline float sqr(float f)  { return f*f; }
    static inline float pow(float base, float exp) { return (float)::pow(base, exp); }

    // Double variants
    static inline double abs(double f)  { return ::fabs(f); }
    static inline double sqrt(double f) { return ::sqrt(f); }
    static inline double ceil(double f) { return ::ceil(f); }
    static inline double sin(double f)  { return ::sin(f); }
    static inline double cos(double f)  { return ::cos(f); }
    static inline double tan(double f)  { return ::tan(f); }
    static inline double atan2(double y, double x) { return ::atan2(y,x); }
    static inline double floor(double x) { return ::floor(x); }

    // 3D vector operations (using float arrays)
    static void set3(const float* v, float* dst);
    static void add3(const float* a, const float* b, float* dst);
    static void sub3(const float* a, const float* b, float* dst);
    static void mul3(float scalar, const float* v, float* dst);
    static float mag3(const float* v);
    static float dot3(const float* a, const float* b);
    static void cross3(const float* a, const float* b, float* dst);
    static void unit3(const float* v, float* dst);
    
    // Matrix operations (3x3, stored as float[9])
    static void identity33(float* mat);
    static void unit33(float* out) { identity33(out); }
    static void transpose33(const float* src, float* dst);
    static void vmul33(const float* mat, const float* vec, float* dst);
    static void mmul33(const float* a, const float* b, float* dst);
    
    // Rotation matrices
    static void euler2matrix(float roll, float pitch, float yaw, float* mat);
    static void matrix2euler(const float* mat, float* roll, float* pitch, float* yaw);
    
    /// Invert symmetric matrix; ~1/3 less calculations due to symmetry
    static void invert33_sym(const float* m, float* out);

    // Add zero3 if it's missing (but I see it should already be there)
    static void zero3(float* out) { out[0] = out[1] = out[2] = 0; }

    // Multiply the vector by the matrix transpose.  Or pre-multiply the
    // matrix by v as a row vector.  Same thing.
    static inline void tmul33(const float* m, const float* v, float* out) {
        float x = v[0], y = v[1], z = v[2];
        out[0] = x*m[0] + y*m[3] + z*m[6];
        out[1] = x*m[1] + y*m[4] + z*m[7];
        out[2] = x*m[2] + y*m[5] + z*m[8];
    }

    static inline void tmul33(float* m, double* v, double* out) {
        double x = v[0], y = v[1], z = v[2];
        out[0] = x*m[0] + y*m[3] + z*m[6];
        out[1] = x*m[1] + y*m[4] + z*m[7];
        out[2] = x*m[2] + y*m[5] + z*m[8];
    }

    static inline void tmul33(double* m, double* v, double* out) {
        double x = v[0], y = v[1], z = v[2];
        out[0] = x*m[0] + y*m[3] + z*m[6];
        out[1] = x*m[1] + y*m[4] + z*m[7];
        out[2] = x*m[2] + y*m[5] + z*m[8];
    }
        // Transpose matrix (for an orthonormal orientation matrix, this
    // is the same as the inverse).
    static inline void trans33(const float* m, float* out) {
        // 0 1 2   Elements 0, 4, and 8 are the same
        // 3 4 5   Swap elements 1/3, 2/6, and 5/7
        // 6 7 8
        out[0] = m[0];
        out[4] = m[4];
        out[8] = m[8];

        float tmp = m[1];
        out[1] = m[3];
        out[3] = tmp;

        tmp = m[2];
        out[2] = m[6];
        out[6] = tmp;

        tmp = m[5];
        out[5] = m[7];
        out[7] = tmp;
    }
};

}; // namespace yasim
#endif // _YASIM_MATH_HPP