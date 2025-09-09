#ifndef _STAB_HEADER_H
#define _STAB_HEADER_H

#include <cmath>
#include <string>
#include <vector>
#include <map>
#include <cfloat>
#include <cassert>
#include <ctime>
#include <corecrt_math_defines.h>

using namespace std;

#define DBL_PI   3.141592653589793
#define DEG2RAD  0.017453292519943   // PI/180.0;
#define RAD2DEG  57.29577951308329   // 180.0/PI;


#define False  0
#define True   1


typedef long long int64; // timestamp
typedef unsigned long long uint64; // timestamp


typedef struct int2 {
    int x, y;
    int2() {}
    int2(int _x, int _y) :x(_x), y(_y) {}
    bool operator !=(int2 v) {
        return (x != v.x) || (y != v.y);
    }
}int2;

typedef struct int3 {
    int x, y, z;
    int3() {}
    int3(int _x, int _y, int _z):x(_x),y(_y),z(_z) {}
}int3;

typedef struct int4 {
    int x, y, w, h;
    int4() {}
    int4(int _x, int _y, int _w, int _h) :x(_x), y(_y), w(_w), h(_h) {}
    bool operator ==(int4 v) {
        return (x == v.x) && (y == v.y) && (w == v.w) && (h == v.h);
    }
    bool operator !=(int4 v) {
        return (x != v.x) || (y != v.y) || (w != v.w) || (h != v.h);
    }
}int4;


typedef struct float3 {
    float x, y, z;
    float3() {}
    float3(float _x, float _y, float _z) :x(_x), y(_y), z(_z) {}
    void operator *=(float s) {
        x *= s;
        y *= s;
        z *= s;
    }
}float3;

typedef struct float4 {
    float x, y, z, w;
    float4() {}
    float4(float _x, float _y, float _z, float _w) :x(_x), y(_y), z(_z), w(_w) {}
    void operator *=(float s) {
        x *= s;
        y *= s;
        z *= s;
        w *= s;
    }
    float4 operator * (float s) {
        return float4(x * s, y * s, z * s, w * s);
    }
    void operator += (float4 f) {
        x += f.x;
        y += f.y;
        z += f.z;
        w += f.w;
    }
    void operator /= (float s) {
        x /= s;
        y /= s;
        z /= s;
        w /= s;
    }
    float4 operator + (float4 f) {
        return float4(x + f.x,
            y + f.y,
            z + f.z,
            w + f.w);
    }
}float4;

typedef struct double3 {
    double x, y, z;
    double3() {}
    double3(double _x, double _y, double _z) :x(_x), y(_y), z(_z) {}
}double3;

typedef struct double4 {
    double x, y, z, w;
    double4() {}
    double4(double _x, double _y, double _z, double _w) :x(_x), y(_y), z(_z),w(_w) {}
}double4;


typedef struct Vector3 {
    double x, y, z;
    Vector3(double _v) :x(_v), y(_v), z(_v) {}
    Vector3() :x(0.0), y(0.0), z(0.0) {}
    Vector3(double _x, double _y, double _z) :x(_x), y(_y), z(_z) {}
    Vector3 operator *(double s) {
        return Vector3(s * x, s * y, s * z);
    }
    Vector3 operator -(Vector3 v) {
        return Vector3(x - v.x, y - v.y, z - v.z);
    }
    Vector3 operator +(Vector3 v) {
        return Vector3(x + v.x, y + v.y, z + v.z);
    }
    Vector3 operator / (double s) {
        return Vector3(x / s, y / s, z / s);
    }
    static Vector3 cross(Vector3 v1, Vector3 v2) {

        return Vector3(v1.y * v2.z - v1.z * v2.y, v1.z * v2.x - v1.x * v2.z, v1.x * v2.y - v1.y * v2.x);
    }
    Vector3 cross(Vector3 v2) {

        return Vector3(y * v2.z - z * v2.y, z * v2.x - x * v2.z, x * v2.y - y * v2.x);
    }
    static double dot(Vector3 v1, Vector3 v2) {
        return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
    }
    static Vector3 from_element(double v) {
        return Vector3(v,v,v);
    }
    void operator +=(Vector3 v) {
        x += v.x;
        y += v.y;
        z += v.z;
    }
    void operator *=(double s) {
        x *= s;
        y *= s;
        z *= s;
    }
    void operator /=(double s) {
        x /= s;
        y /= s;
        z /= s;
    }
    void normalize() {
        double nm = sqrt(x * x + y * y + z * z);
        x /= nm;
        y /= nm;
        z /= nm;
    }
    double norm() {
        return sqrt(x * x + y * y + z * z);
    }
    static Vector3 z_axis() {
        return Vector3(0, 0, 1);
    }
    static Vector3 y_axis() {
        return Vector3(0, 1, 0);
    }
    static Vector3 x_axis() {
        return Vector3(1, 0, 0);
    }
}Vector3;


typedef struct float2 {
    float x, y;
    float2() {}
    float2(float _x, float _y) :x(_x), y(_y) {
    }
    float2 operator * (float s) {
        return float2(x * s, y * s);
    }
    float2 operator * (double s) const {
        return float2(x * s, y * s);
    }
    void operator *= (float s) {
        x *= s;
        y *= s;
    }
    float2 abs()const{
        return float2(fabs(x), fabs(y));
    }
    float2 operator - (float2 f) const {
        return float2(x - f.x, y - f.y);
    }
    float2 operator + (float2 f) {
        return float2(x + f.x, y + f.y);
    }
    float2 component_div(float2 d) {
        return float2(x / d.x, y / d.y);
    }
    float2 component_mul(float2 m) {
        return float2(x * m.x, y * m.y);
    }
    // TODO:verify
    float2 component_div_assign(float2 m) {
        return float2(x / m.x, y / m.y);
    }
    float2 component_mul_assign(float2 m) {
        return float2(x * m.x, y * m.y);
    }
    float norm() {
        return sqrtf(x * x + y * y);
    }
    float length_squared() {
        return norm();
    }
    float length() {
        return norm();
    }
}float2;

typedef struct double2 {
    float x, y;
    double2() {}
    double2(double _x, double _y) :x(_x), y(_y) {
    }
    double2 operator * (double s) {
        return double2(x * s, y * s);
    }
}double2;


typedef struct KernelParams {
    int width; // 4
    int height; // 8
    int stride; // 12
    int output_width; // 16
    int output_height; // 4
    int output_stride; // 8
    int matrix_count; // 12 - for rolling shutter correction. 1 = no correction, only main matrix
    int interpolation; // 16
    int background_mode; // 4
    int flags; // 8
    int bytes_per_pixel; // 12
    int pix_element_count; // 16
    float4 background; // 16
    float2 f; // 8  - focal length in pixels
    float2 c; // 16 - lens center
    float k[12]; // 16,16,16 - distortion coefficients
    float fov; // 4
    float r_limit; // 8
    float lens_correction_amount; // 12
    float input_vertical_stretch; // 16
    float input_horizontal_stretch; // 4
    float background_margin; // 8
    float background_margin_feather; // 12
    float canvas_scale; // 16
    float input_rotation; // 4
    float output_rotation; // 8
    float2 translation2d; // 16
    float4 translation3d; // 16
    int4 source_rect; // 16 - x, y, w, h
    int4 output_rect; // 16 - x, y, w, h
    float4 digital_lens_params; // 16
    float4 safe_area_rect; // 16
    float max_pixel_value; // 4
    //pub distortion_model : stabilize_spirv::DistortionModel, // 8
    //pub digital_lens : stabilize_spirv::DistortionModel, // 12
    float pixel_value_limit; // 16
    float light_refraction_coefficient; // 4
    int plane_index; // 8
    float reserved1; // 12
    float reserved2; // 16
    float4 ewa_coeffs_p; // 16
    float4 ewa_coeffs_q; // 16

    KernelParams(){}

}KernelParams;

 

class OpenCVFisheye {
public:
    static float2 undistort_point(float2 pos, const KernelParams& params);
    static float2 distort_point(float x, float y, float z, const KernelParams& params);
    static double distortion_derivative(double theta, const double* k, int klen);
};

class OpenCVStandard {
public:
    static float2 undistort_point(float2 pos, const KernelParams& params);
    static float2 distort_point(float x, float y, float z, const KernelParams& params);
    static double distortion_derivative(double theta, const double* k, int klen);
}; 

enum KeyframeType {
    Fov = 0,
    VideoRotation, 
    ZoomingSpeed,
    ZoomingCenterX,
    ZoomingCenterY, 
    MaxZoom,
    AdditionalRotationX,
    AdditionalRotationY,
    AdditionalRotationZ,
    AdditionalTranslationX,
    AdditionalTranslationY, 
    AdditionalTranslationZ,
    BackgroundMargin,
    BackgroundFeather,
    LockHorizonAmount, 
    LockHorizonRoll,
    LensCorrectionStrength,
    LightRefractionCoeff,
    SmoothingParamTimeConstant,
    SmoothingParamTimeConstant2,
    SmoothingParamSmoothness,
    SmoothingParamPitch,
    SmoothingParamRoll,
    SmoothingParamYaw,
    VideoSpeed
};

typedef struct tmxyz {
    double x, y, z;
}tmxyz;

typedef struct TimeIMU{
    tmxyz gyro, accl, magn;
    double timestamp_ms;
}TimeIMU;


typedef struct Matrix3 {
    int rows, cols;
    double data[9];
    bool valid;
    double& operator() (int i, int j) { // 括号引用 => 可以修改的左值
        return data[i * 3 + j];
    }
    double& operator() (int i) { // 括号引用 => 可以修改的左值
        return data[i];
    }
    Matrix3():rows(3),cols(3) {}

    Matrix3 operator *(Matrix3 m) const {
        Matrix3 ret;
        ret.data[0] = data[0] * m.data[0] + data[1] * m.data[3] + data[2] * m.data[6];
        ret.data[1] = data[0] * m.data[1] + data[1] * m.data[4] + data[2] * m.data[7];
        ret.data[2] = data[0] * m.data[2] + data[1] * m.data[5] + data[2] * m.data[8];

        ret.data[3] = data[3] * m.data[0] + data[4] * m.data[3] + data[5] * m.data[6];
        ret.data[4] = data[3] * m.data[1] + data[4] * m.data[4] + data[5] * m.data[7];
        ret.data[5] = data[3] * m.data[2] + data[4] * m.data[5] + data[5] * m.data[8];

        ret.data[6] = data[6] * m.data[0] + data[7] * m.data[3] + data[8] * m.data[6];
        ret.data[7] = data[6] * m.data[1] + data[7] * m.data[4] + data[8] * m.data[7];
        ret.data[8] = data[6] * m.data[2] + data[7] * m.data[5] + data[8] * m.data[8];
        return ret;
    }

    Matrix3 operator *(float s) {
        Matrix3 ret;
        for (int t = 0; t < 9; t++) {
            ret.data[t] = data[t] * s;
        }
        return ret;
    }

    Matrix3 operator -(Matrix3 m) {
        Matrix3 ret;
        for (int i = 0; i < 9; i++) {
            ret.data[i] = data[i] - m.data[i];
        }
        return ret;
    }
    // 计算各个元素的和
    double sum()const {
        double ret = 0.0;
        ret += data[0]; ret += data[1]; ret += data[2];
        ret += data[3]; ret += data[4]; ret += data[5];
        ret += data[6]; ret += data[7]; ret += data[8];
        return ret;
    }

    float3 operator *(float3 s) { // 3x3 * 3*1 => 3*1 矩阵与向量相乘 => 得到新的向量
        float3 ret;
        ret.x = data[0] * s.x + data[1] * s.y + data[2] * s.z;
        ret.y = data[3] * s.x + data[4] * s.y + data[5] * s.z;
        ret.z = data[6] * s.x + data[7] * s.y + data[8] * s.z;
        return ret;
    }
    Vector3 operator *(Vector3 v) {
        Vector3 ret;
        ret.x = data[0] * v.x + data[1] * v.y + data[2] * v.z;
        ret.y = data[3] * v.x + data[4] * v.y + data[5] * v.z;
        ret.z = data[6] * v.x + data[7] * v.y + data[8] * v.z;
        return ret;
    }

    static Matrix3 identity() {
        Matrix3 ret;
        ret.data[0] = 1; ret.data[1] = 0; ret.data[2] = 0;
        ret.data[3] = 0; ret.data[4] = 1; ret.data[5] = 0;
        ret.data[6] = 0; ret.data[7] = 0; ret.data[8] = 1;
        return ret;
    }

    void JacobiSVD(Matrix3& At, Matrix3& _W, Matrix3& Vt)
    {
        double minval = FLT_MIN;
        double eps = (double)(FLT_EPSILON * 2);
        const int m = At.rows;
        const int n = _W.rows;
        const int n1 = m; // urows
        std::vector<double> W(n, 0.);

        for (int i = 0; i < n; i++) {
            double sd{ 0. };
            for (int k = 0; k < m; k++) {
                double t = At(i, k);
                sd += (double)t * t;
            }
            W[i] = sd;

            for (int k = 0; k < n; k++) {
                Vt(i, k) = 0;
            }
            Vt(i, i) = 1;
        }

        int max_iter = std::max(m, 30);
        for (int iter = 0; iter < max_iter; iter++) {
            bool changed = false;
            double c, s;

            for (int i = 0; i < n - 1; i++) {
                for (int j = i + 1; j < n; j++) {
                    double a = W[i], p = 0, b = W[j];

                    for (int k = 0; k < m; k++)
                        p += (double)At(i, k) * At(j, k);

                    if (std::abs(p) <= eps * std::sqrt((double)a * b))
                        continue;

                    p *= 2;
                    double beta = a - b, gamma = hypot(p, beta); // sqrt(p*p + beta*beta)
                    if (beta < 0) {
                        double delta = (gamma - beta) * 0.5;
                        s = (double)std::sqrt(delta / gamma);
                        c = (double)(p / (gamma * s * 2));
                    }
                    else {
                        c = (double)std::sqrt((gamma + beta) / (gamma * 2));
                        s = (double)(p / (gamma * c * 2));
                    }

                    a = b = 0;
                    for (int k = 0; k < m; k++) {
                        double t0 = c * At(i, k) + s * At(j, k);
                        double t1 = -s * At(i, k) + c * At(j, k);
                        At(i, k) = t0; At(j, k) = t1;

                        a += (double)t0 * t0; b += (double)t1 * t1;
                    }
                    W[i] = a; W[j] = b;

                    changed = true;

                    for (int k = 0; k < n; k++) {
                        double t0 = c * Vt(i, k) + s * Vt(j, k);
                        double t1 = -s * Vt(i, k) + c * Vt(j, k);
                        Vt(i, k) = t0; Vt(j, k) = t1;
                    }
                }
            }

            if (!changed)
                break;
        }

        for (int i = 0; i < n; i++) {
            double sd{ 0. };
            for (int k = 0; k < m; k++) {
                double t = At(i, k);
                sd += (double)t * t;
            }
            W[i] = std::sqrt(sd);
        }

        for (int i = 0; i < n - 1; i++) {
            int j = i;
            for (int k = i + 1; k < n; k++) {
                if (W[j] < W[k])
                    j = k;
            }
            if (i != j) {
                std::swap(W[i], W[j]);

                for (int k = 0; k < m; k++)
                    std::swap(At(i, k), At(j, k));

                for (int k = 0; k < n; k++)
                    std::swap(Vt(i, k), Vt(j, k));
            }
        }

        for (int i = 0; i < n; i++)
            _W(i, 0) = (double)W[i];

        srand(time(nullptr));

        for (int i = 0; i < n1; i++) {
            double sd = i < n ? W[i] : 0;

            for (int ii = 0; ii < 100 && sd <= minval; ii++) {
                // if we got a zero singular value, then in order to get the corresponding left singular vector
                // we generate a random vector, project it to the previously computed left singular vectors,
                // subtract the projection and normalize the difference.
                const double val0 = (double)(1. / m);
                for (int k = 0; k < m; k++) {
                    unsigned int rng = rand() % 4294967295; // 2^32 - 1
                    double val = (rng & 256) != 0 ? val0 : -val0;
                    At(i, k) = val;
                }
                for (int iter = 0; iter < 2; iter++) {
                    for (int j = 0; j < i; j++) {
                        sd = 0;
                        for (int k = 0; k < m; k++)
                            sd += At(i, k) * At(j, k);
                        double asum = 0;
                        for (int k = 0; k < m; k++) {
                            double t = (double)(At(i, k) - sd * At(j, k));
                            At(i, k) = t;
                            asum += std::abs(t);
                        }
                        asum = asum > eps * 100 ? 1 / asum : 0;
                        for (int k = 0; k < m; k++)
                            At(i, k) *= asum;
                    }
                }

                sd = 0;
                for (int k = 0; k < m; k++) {
                    double t = At(i, k);
                    sd += (double)t * t;
                }
                sd = std::sqrt(sd);
            }

            double s = (double)(sd > minval ? 1 / sd : 0.);
            for (int k = 0; k < m; k++)
                At(i, k) *= s;
        }
    }
    
    int svd(const Matrix3& matSrc,
        Matrix3& matD, Matrix3& matU, Matrix3& matVt)
    {
        int m = matSrc.rows;
        int n = matSrc.cols;

        bool at = false;
        if (m < n) {
            std::swap(m, n);
            at = true;
        }

        matD.zeros();
        matU.zeros();
        matVt.zeros();

        Matrix3 tmp_u = matU, tmp_v = matVt;

        Matrix3 tmp_a, tmp_a_;
        if (!at)
            tmp_a = matSrc.transpose();
        else
            tmp_a = matSrc;

        if (m == n) {
            tmp_a_ = tmp_a;
        }
        else {
            tmp_a_.zeros();

            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < m; j++) {
                    tmp_a_(i, j) = tmp_a(i, j);
                }
            }
        }
        JacobiSVD(tmp_a_, matD, tmp_v);

        if (!at) {
            matU = tmp_a_.transpose();
            matVt = tmp_v;
        }
        else {
            matU = tmp_v.transpose();
            matVt = tmp_a_;
        }

        return 0;
    }

    Matrix3 pseudo_inverse(double eps) {  // 伪逆矩阵：在矩阵非方阵或奇异时的求解方法(借助SVD分解) 
        Matrix3 D, U, Vt;

        Matrix3 src;
        memcpy(src.data, data, 9 * sizeof(double));
        if (svd(src, D, U, Vt) != 0) {
            fprintf(stderr, "singular value decomposition fail\n");
            return src;
        }

        int m = src.rows;
        int n = src.cols;

        Matrix3 Drecip, DrecipT, Ut, V;

        V = Vt.transpose();
        Ut = U.transpose();

        if (m < n)
            std::swap(m, n);

        Drecip.zeros();

        for (int i = 0; i < n; ++i) {

            if (D(i, 0) > eps)
                Drecip(i, i) = 1.0f / D(i, 0);
        }

        if (src.rows < src.cols)
            DrecipT = Drecip.transpose();
        else
            DrecipT = Drecip;

        return V * DrecipT * Ut;
    }
    Matrix3 inverse() { // 旋转矩阵的逆是其转置矩阵
        
#if 1
        Matrix3 ret;
        // double d = (_Tp)determinant(a);
        // 行列式的值
        double a0 = data[0], a1 = data[1], a2 = data[2];
        double a3 = data[3], a4 = data[4], a5 = data[5];
        double a6 = data[6], a7 = data[7], a8 = data[8];
        // 行列式的值
        double d = a0 * (a4 * a8 - a7 * a5) - a1 * (a3 * a8 - a6 * a5) + a2 * (a3 * a7 - a6 * a4);
        if (d != 0.0)
        {
            // 逆矩阵
            d = 1.0 / d;
            ret.data[0] = (a4 * a8 - a5 * a7) * d;
            ret.data[1] = (a2 * a7 - a1 * a8) * d;
            ret.data[2] = (a1 * a5 - a2 * a4) * d;

            ret.data[3] = (a5 * a6 - a3 * a8) * d;
            ret.data[4] = (a0 * a8 - a2 * a6) * d;
            ret.data[5] = (a2 * a3 - a0 * a5) * d;

            ret.data[6] = (a3 * a7 - a4 * a6) * d;
            ret.data[7] = (a1 * a6 - a0 * a7) * d;
            ret.data[8] = (a0 * a4 - a1 * a3) * d;
        }
#else
        // 转置矩阵
        Matrix3 ret;
        ret.data[0] = data[0]; ret.data[1] = data[3]; ret.data[2] = data[6];
        ret.data[3] = data[1]; ret.data[4] = data[4]; ret.data[5] = data[7];
        ret.data[6] = data[2]; ret.data[7] = data[5]; ret.data[8] = data[8];

#endif
        return ret;
    }
    Matrix3 operator +(double df) {
        Matrix3 ret;
        ret.data[0] += df; ret.data[1] += df; ret.data[2] += df;
        ret.data[3] += df; ret.data[4] += df; ret.data[5] += df;
        ret.data[6] += df; ret.data[7] += df; ret.data[8] += df;
        return ret;
    }
    bool isNone() {
        return !valid;
    }
    Matrix3 transpose() const {
        Matrix3 ret;
        ret.data[0] = data[0]; ret.data[1] = data[3]; ret.data[2] = data[6];
        ret.data[3] = data[1]; ret.data[4] = data[4]; ret.data[5] = data[7];
        ret.data[6] = data[2]; ret.data[7] = data[5]; ret.data[8] = data[8];
        return ret;
    }
    void zeros() {
        memset(data, 0, 9 * sizeof(double));
    }
}Matrix3;

static Matrix3 new_rotation(double angle) { // 弧度
    // 2D rotation
    Matrix3 ret;
    memset(ret.data, 0, 9 * sizeof(double));
    ret.data[0] = cos(angle); ret.data[1] = -sin(angle);
    ret.data[3] = sin(angle); ret.data[4] = cos(angle);
    ret.data[8] = 1.0;
    return ret;
}

/// Creates a new quaternion from its individual components. Note that the arguments order does
/// **not** follow the storage order.
///
/// The storage order is `[ i, j, k, w ]` while the arguments for this functions are in the
/// order `(w, i, j, k)`.
///
/// # Example
///
/// # use nalgebra::{Quaternion, Vector4};
/// let q = Quaternion::new(1.0, 2.0, 3.0, 4.0);
/// assert!(q.i == 2.0 && q.j == 3.0 && q.k == 4.0 && q.w == 1.0);
/// assert_eq!(*q.as_vector(), Vector4::new(2.0, 3.0, 4.0, 1.0));
///
//
// quat64的实现是将na::quaternion与quat64合起来,前者构造函数形式na::quaternion(w,x,y,z)，
// 实际内部存储[x,y,z,w]
//

typedef struct Vector4 {
    double x, y, z, w;
    Vector4() {}
    Vector4(double _x, double _y, double _z, double _w) :x(_x), y(_y), z(_z), w(_w) {}
}Vector4;


typedef struct Quat64 {
    double w, x, y, z; // 哈米尔顿四元数形式(w,x,y,z)
    Quat64() {}
    Quat64(double _w, double _x, double _y, double _z):x(_x), y(_y), z(_z), w(_w) {}
    Vector4 as_vector() {
        return Vector4(w, x, y, z);
    }
    static Quat64 from_quaternion(Quat64 q) {
        // 归一化: TODO: 需验此处理逻辑
        double nm = sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        Quat64 qr(q.w / nm, q.x / nm, q.y / nm, q.z / nm);
        return qr;
    }
    static Quat64 from_parts(double w, Vector3 v) { // verify:ok
        return Quat64(w, v.x, v.y, v.z);
    }
    static Quat64 identity() {
        return Quat64(1,0,0,0);
    }
    double norm() {
        return sqrt(w * w + x * x + y * y + z * z);
    }
    void normalize()
    {
        double nm = sqrt(w * w + x * x + y * y + z * z);
        w /= nm;
        x /= nm;
        y /= nm;
        z /= nm;
    }

    // 静态slerp函数
    static Quat64 slerp(Quat64 qa, Quat64 qb, double t) {
        double costheta = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
        if (t < 1e-8)
            return qa;
        else if ((1 - t) < 1e-8)
            return qb;
        else if (t > 1 || t < 0)
        {
            printf("==>> slerp: Error: t should be [0,1], t=%f", t);
            return qa;
        }

        if (abs(costheta - 1.0) < 1e-6)
            return qa;

        if (costheta < 0)
        {
            costheta = -costheta;
            qb = Quat64(-qb.w, -qb.x, -qb.y, -qb.z);
        }
#if 0
        double theta = acos(costheta);
        double f1 = sin((1.0 - t) * theta) / sin(theta);
        double f2 = sin(t * theta) / sin(theta);
#else
        double sintheta = sqrt(1.0 - costheta * costheta);
        double angle = atan2(sintheta, costheta);
        double f1 = sin((1.0 - t) * angle) / sintheta;
        double f2 = sin(t * angle) / sintheta;
#endif
        Quat64 q = qa * f1 + qb * f2;
        //q.normalize();
        return q;

    }

    Quat64 slerp(Quat64 qb, double t) {

        // 对qb和qa先执行归一化 => 避免模长大于1.0
        normalize();
        qb.normalize();

        Quat64 qa(w,x,y,z);
        double costheta = qb.w * w + qb.x * x + qb.y * y + qb.z * z;        
        if (t < 1e-8)
            return qa;
        else if ((1 - t) < 1e-8)
            return qb;
        else if (t > 1 || t < 0)
        {
            printf("==>> slerp: Error: t should be [0,1], t=%f", t);
            return qa;
        }

        if (abs(costheta - 1.0) < 1e-6)
            return qa;

        if (costheta < 0)
        {
            costheta = -costheta;
            qb = Quat64(-qb.w, -qb.x, -qb.y, -qb.z);
        }
        double theta = acos(costheta);

        //double sintheta = sqrt(1.0 - costheta * costheta);
        //double angle2 = atan2(sintheta, costheta);

        double f1 = sin((1.0 - t) * theta) / sin(theta);
        double f2 = sin(t * theta) / sin(theta);
        Quat64 q = qa * f1 + qb * f2;
        //q.normalize(); // 由于浮点数计算的误差，连续slerp插值会使得四元数模长norm大于1.0 => 造成acos(x)产生nan值
        return q;
    }

    Quat64 conj() const { // 单位四元数的逆 <=> 共轭
        return Quat64(w, -x, -y, -z);
    }
    Quat64 inverse() {
        Quat64 conj(w, -x, -y, -z); // 共轭
        // 归一化
        conj.normalize();
        return conj;
    }
    //Quat64 operator *(const Quat64 q) { // multiply
    //    Quat64 ret;
    //    double p0 = w, p1 = x, p2 = y, p3 = z;
    //    double q0 = q.x, q1 = q.y, q2 = q.z, q3 = q.w;
    //    ret.w = p3 * q3 - p0 * q0 - p1 * q1 - p2 * q2 ;
    //    ret.z = p3 * q0 + p0 * q3 + p1 * q2 - p2 * q1;
    //    ret.x = p3 * q1 - p0 * q2 + p1 * q3 + p2 * q0;
    //    ret.y = p3 * q2 + p0 * q1 - p1 * q0 + p2 * q3;
    //    return ret;
    // }
    //
    // src\core\imu_integration\complementary_v2.rs
    //fn quaternion_multiplication(p0: f64, p1 : f64, p2 : f64, p3 : f64, q0 : f64, q1 : f64, q2 : f64, q3 : f64) -> (f64, f64, f64, f64) {
    //    ( // r = p q
    //        p0 * q0 - p1 * q1 - p2 * q2 - p3 * q3,
    //        p0 * q1 + p1 * q0 + p2 * q3 - p3 * q2,
    //        p0 * q2 - p1 * q3 + p2 * q0 + p3 * q1,
    //        p0 * q3 + p1 * q2 - p2 * q1 + p3 * q0
    //        )
    //}

    //Quat64 operator *(const Quat64 q) { // multiply
    //    Quat64 ret;
    //    double p0 = w, p1 = x, p2 = y, p3 = z;
    //    double q0 = q.w, q1 = q.x, q2 = q.y, q3 = q.z;
    //    ret.w = p0 * q0 - p1 * q1 - p2 * q2 - p3 * q3;
    //    ret.x = p0 * q1 + p1 * q0 + p2 * q3 - p3 * q2;
    //    ret.y = p0 * q2 - p1 * q3 + p2 * q0 + p3 * q1;
    //    ret.z = p0 * q3 + p1 * q2 - p2 * q1 + p3 * q0;
    //    return ret;
    //}

     Quat64 operator *(const Quat64 q) { // multiply
        Quat64 ret;
        //double p0 = w, p1 = x, p2 = y, p3 = z;
        //double q0 = q.w, q1 = q.x, q2 = q.y, q3 = q.z;
        //ret.w = p0 * q0 - p1 * q1 - p2 * q2 - p3 * q3;
        //ret.x = p0 * q1 + p1 * q0 + p2 * q3 - p3 * q2;
        //ret.y = p0 * q2 - p1 * q3 + p2 * q0 + p3 * q1;
        //ret.z = p0 * q3 + p1 * q2 - p2 * q1 + p3 * q0;

        ret.w = w * q.w - x * q.x - y * q.y - z * q.z;
        ret.x = w * q.x + x * q.w + y * q.z - z * q.y;
        ret.y = w * q.y - x * q.z + y * q.w + z * q.x;
        ret.z = w * q.z + x * q.y - y * q.x + z * q.w;

        // [3] * rhs[3] - [0] * rhs[0] - [1] * rhs[1] - [2] * rhs[2],
        // [3] * rhs[0] + [0] * rhs[3] + [1] * rhs[2] - [2] * rhs[1],
        // [3] * rhs[1] - [0] * rhs[2] + [1] * rhs[3] + [2] * rhs[0],
        // [3] * rhs[2] + [0] * rhs[1] - [1] * rhs[0] + [2] * rhs[3])

        return ret;
    }
    
    void operator *= (Quat64 q) { // multiply 
        Quat64 ret;
        double p0 = w, p1 = x, p2 = y, p3 = z;
        double q0 = q.w, q1 = q.x, q2 = q.y, q3 = q.z;
        w = p0 * q0 - p1 * q1 - p2 * q2 - p3 * q3;
        x = p1 * q0 + p0 * q1 + p2 * q3 - p3 * q2;
        y = p2 * q0 + p0 * q2 + p3 * q1 - p1 * q3;
        z = p3 * q0 + p0 * q3 + p1 * q2 - p2 * q1;
    }

    static Quat64 mul (Quat64 lhs, Quat64 rhs) {
        double w1 = lhs.w;
        double w2 = rhs.w;
        Vector3 v1(lhs.x, lhs.y, lhs.z);
        Vector3 v2(rhs.x, rhs.y, rhs.z);
        double w3 = w1 * w2 - Vector3::dot(v1, v2);
        Vector3 v3 = Vector3::cross(v1, v2) + v2 * w1 + v1 * w2;
        return Quat64(w3, v3.x, v3.y, v3.z);
    }
    Quat64 conjugate() {
        return Quat64(w,-x, -y, -z);
    }
    static Quat64 from_rotation_matrix(Matrix3 rot) {

        double m[3][3];
        m[0][0] = rot.data[0]; m[0][1] = rot.data[1]; m[0][2] = rot.data[2];
        m[1][0] = rot.data[3]; m[1][1] = rot.data[4]; m[1][2] = rot.data[5];
        m[2][0] = rot.data[6]; m[2][1] = rot.data[7]; m[2][2] = rot.data[8];

        double q1 = sqrt(m[0][0] + m[1][1] + m[2][2] + 1) / 2;
        double q2, q3, q4, tr, s;
        if (q1 != 0.0) {
            q2 = (m[2][1] - m[1][2]) / 4 / q1;
            q3 = (m[0][2] - m[2][0]) / 4 / q1;
            q4 = (m[1][0] - m[0][1]) / 4 / q1;
        }
        else {
            tr = m[0][0] + m[1][1] + m[2][2];
            if (tr > 0) {
                s = sqrt(tr + 1.0) * 2;
                q1 = 0.25 * s;
                q2 = (m[2][1] - m[1][2]) / s;
                q3 = (m[0][2] - m[2][0]) / s;
                q4 = (m[1][0] - m[0][1]) / s;
            }
            else if ((m[0][0] > m[1][1]) && (m[0][0] > m[2][2])) {
                s = sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2;
                q1 = (m[2][1] - m[1][2]) / s;
                q2 = 0.25 * s;
                q3 = (m[0][1] + m[1][0]) / s;
                q4 = (m[0][2] + m[2][0]) / s;
            }
            else if (m[1][1] > m[2][2])
            {
                s = sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2;
                q1 = (m[0][2] - m[2][0]) / s;
                q2 = (m[0][1] + m[1][0]) / s;
                q3 = 0.25 * s;
                q4 = (m[1][2] + m[2][1]) / s;
            }
            else {
                s = sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2;
                q1 = (m[1][0] - m[0][1]) / s;
                q2 = (m[0][2] + m[2][0]) / s;
                q3 = (m[1][2] + m[2][1]) / s;
                q4 = 0.25 * s;
            }
        }

        return Quat64(q1,q2, q3, q4); // w,x,y,z
    }
    /*
    /// let q = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), f32::consts::FRAC_PI_6);
    /// let rot = q.to_rotation_matrix();
    /// let expected = Matrix3::new(0.8660254, -0.5,      0.0,
    ///                             0.5,       0.8660254, 0.0,
    ///                             0.0,       0.0,       1.0);
    ///
    /// assert_relative_eq!(*rot.matrix(), expected, epsilon = 1.0e-6);
    */
    Matrix3 to_rotation_matrix() const {

        /*
        double qq[] = { w * w, x * x, y * y, z * z };
        double q[] = { w,x,y,z };
        double rot[] = { qq[0] + qq[1] - qq[2] - qq[3],      2 * q[1] * q[2] - 2 * q[0] * q[3], 2 * q[1] * q[3] + 2 * q[0] * q[2],
                         2 * q[1] * q[2] + 2 * q[0] * q[3],  qq[0] - qq[1] + qq[2] - qq[3],     2 * q[2] * q[3] - 2 * q[0] * q[1],
                         2 * q[1] * q[3] - 2 * q[0] * q[2],  2 * q[2] * q[3] + 2 * q[0] * q[1], qq[0] - qq[1] - qq[2] + qq[3] };
        mat33d RotM(rot);
        return RotM;
        */
        double ww = w * w;
        double ii = x * x;
        double jj = y * y;
        double kk = z * z;
        double ij = x * y * 2.0;
        double wk = w * z * 2.0;
        double wj = w * y * 2.0;
        double ik = x * z * 2.0;
        double jk = y * z * 2.0;
        double wi = w * x * 2.0;

        Matrix3 rm;
        rm.data[0] = ww + ii - jj - kk;
        rm.data[1] = ij - wk;
        rm.data[2] = wj + ik;
        rm.data[3] = wk + ij;
        rm.data[4] = ww - ii + jj - kk;
        rm.data[5] = jk - wi;
        rm.data[6] = ik - wj;
        rm.data[7] = wi + jk;
        rm.data[8] = ww - ii - jj + kk;
        return rm;
    }

    double clamp(double v, double L, double H) {
        return min(H, max(L, v));
    }
    double angle() { // (axis, angle)
        // w = cos(angle * 0.5);
        return 2.0 * acos(min(1.0,w));
    }
    Quat64 operator /(Quat64 q) {
        return Quat64(w,x, y, z) * q.inverse(); // q1 / q2 = q1 * q2.inverse()
    }

    // 轴向量不必归一化(内部归一化), 角度为弧度
    static Quat64 from_axis_angle(Vector3 axis, double angle) { // verify:ok
        axis.normalize();
        double sang = sin(angle * 0.5);
        double cang = cos(angle * 0.5);
        return from_parts(cang, axis * sang);
    }
    static void to_axis_angle(Vector3& axis, double& angle, Quat64 q) {// verify:ok
        angle = q.angle();
        axis = Vector3(q.x, q.y, q.z) / sin(angle * 0.5);
    }
    
    // na::quaternion::from_euler_angles(roll, pitch, yaw)
    //
    static Quat64 from_euler_angles(double roll, double pitch, double yaw) {
        // x(roll) / y(pitch) / z(yaw)
        double  angle;
        double  sinRoll, sinPitch, sinYaw, cosRoll, cosPitch, cosYaw;

        angle = yaw * 0.50;
        sinYaw = sin(angle);
        cosYaw = cos(angle);

        angle = pitch * 0.50;
        sinPitch = sin(angle);
        cosPitch = cos(angle);

        angle = roll * 0.50;
        sinRoll = sin(angle);
        cosRoll = cos(angle);

        double _y = cosRoll * sinPitch * cosYaw + sinRoll * cosPitch * sinYaw;
        double _z = cosRoll * cosPitch * sinYaw - sinRoll * sinPitch * cosYaw;
        double _x = sinRoll * cosPitch * cosYaw - cosRoll * sinPitch * sinYaw;
        double _w = cosRoll * cosPitch * cosYaw + sinRoll * sinPitch * sinYaw;

        double mag = _x * _x + _y * _y + _z * _z + _w * _w;
        return Quat64(_w / mag, _x / mag, _y / mag, _z / mag);
    }

    Vector3 euler_angles() {

        /*
         // roll (x-axis rotation)
        double sinr_cosp = +2.0 * (w * x + y * z);
        double cosr_cosp = +1.0 - 2.0 * (x * x + y * y);
        roll = atan2(sinr_cosp, cosr_cosp);

        // pitch (y-axis rotation)
        double sinp = +2.0 * (w * y - z * x);
        if (fabs(sinp) >= 1)
            pitch = copysign(M_PI / 2, sinp); // use 90 degrees if out of range
        else
            pitch = asin(sinp);

        // yaw (z-axis rotation)
        double siny_cosp = +2.0 * (w * z + x * y);
        double cosy_cosp = +1.0 - 2.0 * (y * y + z * z);
        yaw = atan2(siny_cosp, cosy_cosp);
        */

        float roll = atan2(2 * (w * x + z * y), 1 - 2 * (x * x + y * y));
        float pitch = asin(clamp(2 * (w * y - x * z), -1.0f, 1.0f));
        float yaw = atan2(2 * (w * z + x * y), 1 - 2 * (z * z + y * y));

        return Vector3(roll, pitch, yaw);
        //return Vector3(RAD2DEG * roll, RAD2DEG * pitch, RAD2DEG * yaw);
    }

    static Quat64 from_imag(Vector3 v) {
        return Quat64(0.0,v.x, v.y, v.z);
    }
    /*
    /// # #[macro_use] extern crate approx;
    /// # use nalgebra::Quaternion;
    /// let q = Quaternion::new(1.683647, 1.190289, 0.0, 0.0);
    /// assert_relative_eq!(q.exp_eps(1.0e-6), Quaternion::new(2.0, 5.0, 0.0, 0.0), epsilon = 1.0e-5);
    ///
    /// // Singular case.
    /// let q = Quaternion::new(0.0000001, 0.0, 0.0, 0.0);
    /// assert_eq!(q.exp_eps(1.0e-6), Quaternion::identity());
    */
    Quat64 exps(double eps=1e-6) { // OK
        double nn = x * x + y * y + z * z;
        if (nn < eps * eps) {
            return Quat64::identity();
        }
        else {
            double w_exp = exp(w);
            double n = sqrt(nn);
            Vector3 nv = Vector3(x, y, z) * (w_exp * sin(n) / n);
            return from_parts(w_exp * cos(n), nv);
        }
    }
    static Quat64 from_scaled_axis(Vector3 sv) { // TODO:验证
        double two = 2.0;
        Quat64 q = Quat64::from_imag(sv * 0.5).exps();
        return q;
    }
    Quat64 operator *(float s) {
        return Quat64(w * s, x * s, y * s, z * s);
    }
    Quat64 operator +(Quat64 q) {
        return Quat64(w + q.w, x + q.x, y + q.y, z + q.z);
    }
    Quat64 operator -(Quat64 q) {
        return Quat64(w - q.w, x - q.x, y - q.y, z - q.z);
    }
    /*
    Vector3 operator *(Vector3 v) {

        // Extract the vector part of the quaternion
        Vector3 u(x, y, z);

        // Extract the scalar part of the quaternion
        double s = w;

        // Do the math
        return u * Vector3::dot(u, v) * 2.0
            + v *(s * s - Vector3::dot(u, u))
            + Vector3::cross(u, v) * s * 2.0;
    }
    */
    /* src\core\imu_integration\complementary_v2.rs
    fn rotate_vector_by_quaternion(x: f64, y : f64, z : f64, q0 : f64, q1 : f64, q2 : f64, q3 : f64) -> (f64, f64, f64) {
        (
            (q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * x + 2.0 * (q1 * q2 - q0 * q3) * y + 2.0 * (q1 * q3 + q0 * q2) * z,
            2.0 * (q1 * q2 + q0 * q3) * x + (q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3) * y + 2.0 * (q2 * q3 - q0 * q1) * z,
            2.0 * (q1 * q3 - q0 * q2) * x + 2.0 * (q2 * q3 + q0 * q1) * y + (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * z
            )
    }
    */
    Vector3 operator *(Vector3 v) {
        double ww = w * w;
        double ii = x * x;
        double jj = y * y;
        double kk = z * z;
        double ij = x * y * 2.0;
        double wk = w * z * 2.0;
        double wj = w * y * 2.0;
        double ik = x * z * 2.0;
        double jk = y * z * 2.0;
        double wi = w * x * 2.0;

        double data0 = ww + ii - jj - kk;
        double data1 = ij - wk;
        double data2 = wj + ik;
        double data3 = wk + ij;
        double data4 = ww - ii + jj - kk;
        double data5 = jk - wi;
        double data6 = ik - wj;
        double data7 = wi + jk;
        double data8 = ww - ii - jj + kk;

        double xx = Vector3::dot(v, Vector3(data0, data1, data2));
        double yy = Vector3::dot(v, Vector3(data3, data4, data5));
        double zz = Vector3::dot(v, Vector3(data6, data7, data8));

        return Vector3(xx,yy,zz);
    }
   
}Quat64;
typedef map<int64, Quat64> TimeQuat;
typedef map<int64, Vector3> TimeVec;


typedef struct Rotation3 { // 3x3的矩阵
    double data[9];
    bool isNone; // 是否有效(被设置)

    Rotation3():isNone(true) {} // 默认设为无效
    void setNone() { isNone = true; }

    // 将旋转应用到向量v上
    void transform_vector(double *v) const {

        double x = data[0] * v[0] + data[1] * v[1] + data[2] * v[2];
        double y = data[3] * v[0] + data[4] * v[1] + data[5] * v[2];
        double z = data[6] * v[0] + data[7] * v[1] + data[8] * v[2];
        v[0] = x;
        v[1] = y;
        v[2] = z;   
    }

    // 使用弧度:欧拉角 => 旋转矩阵
    /// Creates a new rotation from Euler angles.
    ///
    /// The primitive rotations are applied in order: 1 roll − 2 pitch − 3 yaw.
    ///
    /// # Example
    /// ```
    /// # #[macro_use] extern crate approx;
    /// # use nalgebra::Rotation3;
    /// let rot = Rotation3::from_euler_angles(0.1, 0.2, 0.3);
    /// let euler = rot.euler_angles();
    /// assert_relative_eq!(euler.0, 0.1, epsilon = 1.0e-6);
    /// assert_relative_eq!(euler.1, 0.2, epsilon = 1.0e-6);
    /// assert_relative_eq!(euler.2, 0.3, epsilon = 1.0e-6);
    //static Rotation3 from_euler_angles(double pitch_rad, double roll_rad, double yaw_rad) {
    static Rotation3 from_euler_angles(double roll_rad, double pitch_rad, double yaw_rad) {

        double sr = sin(roll_rad), cr = cos(roll_rad);
        double sp = sin(pitch_rad), cp = cos(pitch_rad);
        double sy = sin(yaw_rad), cy = cos(yaw_rad);
        Rotation3 ret;
        ret.data[0] = cy * cp;
        ret.data[1] = cy * sp * sr - sy * cr;
        ret.data[2] = cy * sp * cr + sy * sr;
        ret.data[3] = sy * cp;
        ret.data[4] = sy * sp * sr + cy * cr;
        ret.data[5] = sy * sp * cr - cy * sr;
        ret.data[6] = -sp;
        ret.data[7] = cp * sr;
        ret.data[8] = cp * cr;
        return ret;
    }
    //// 实现：Rotation3 * Quat64 => Quat64 的运算
    Quat64 operator *(Quat64 q) {
        Matrix3 rm;
        memcpy(rm.data, data, 9 * sizeof(double));
        Quat64 qq = Quat64::from_rotation_matrix(rm);

        return qq * q;
    }
    /// Builds a 3D rotation matrix from an axis and a rotation angle.
    ///
    /// # Example
    /// ```
    /// # #[macro_use] extern crate approx;
    /// # use std::f32;
    /// # use nalgebra::{Rotation3, Point3, Vector3};
    /// let axis = Vector3::y_axis();
    /// let angle = f32::consts::FRAC_PI_2;
    /// // Point and vector being transformed in the tests.
    /// let pt = Point3::new(4.0, 5.0, 6.0);
    /// let vec = Vector3::new(4.0, 5.0, 6.0);
    /// let rot = Rotation3::from_axis_angle(&axis, angle);
    ///
    /// assert_eq!(rot.axis().unwrap(), axis);
    /// assert_eq!(rot.angle(), angle);
    /// assert_relative_eq!(rot * pt, Point3::new(6.0, 5.0, -4.0), epsilon = 1.0e-6);
    /// assert_relative_eq!(rot * vec, Vector3::new(6.0, 5.0, -4.0), epsilon = 1.0e-6);
    ///
    /// // A zero vector yields an identity.
    /// assert_eq!(Rotation3::from_scaled_axis(Vector3::<f32>::zeros()), Rotation3::identity());
    static Matrix3 from_axis_angle(Vector3 axis, double angle) {
        
        if (angle > 0.0) {

            double ux = axis.x;
            double uy = axis.y;
            double uz = axis.z;
            double sqx = ux * ux;
            double sqy = uy * uy;
            double sqz = uz * uz;
            double sinA = sin(angle);
            double cosA = cos(angle);
            double one_m_cos = 1.0 - cosA;

            Matrix3 ret;
            ret.data[0] = sqx + (1.0 - sqx) * cosA;
            ret.data[0] = ux * uy * one_m_cos - uz * sinA;
            ret.data[0] = ux * uz * one_m_cos + uy * sinA;
            ret.data[0] = ux * uy * one_m_cos + uz * sinA;
            ret.data[0] = sqy + (1.0 - sqy) * cosA;
            ret.data[0] = uy * uz * one_m_cos - ux * sinA;
            ret.data[0] = ux * uz * one_m_cos - uy * sinA;
            ret.data[0] = uy * uz * one_m_cos + ux * sinA;
            ret.data[0] = sqz + (1.0 - sqz) * cosA;
            return ret;
        }
        else {
            // identity
            Matrix3 ret;
            memset(ret.data, 0, 9 * sizeof(double));
            ret.data[0] = 1.0;
            ret.data[4] = 1.0;
            ret.data[8] = 1.0;
            return ret;
        }
    }

}Rotation3;

//#include "Biquad.h"

typedef struct Lowpass {
    
    void filter_gyro(vector<TimeIMU>& tm);
    
    static bool filter_gyro_forward_backward(double freq, double sample_rate, vector<TimeIMU>& tm);
    static bool filter_quats_forward_backward(double freq, double sample_rate, TimeQuat& data);

}Lowpass;


typedef struct IMUTransforms {
public:

    string imu_orientation;
    double imu_rotation_angles[3];
    double acc_rotation_angles[3];
    Rotation3 imu_rotation;
    Rotation3 acc_rotation;
    double imu_lpf;
    double gyro_bias[3];
    bool flag_imu_rotation_angles; // 标记 => 是否有设置imu_rotation_angles
    bool flag_acc_rotation_angles; // 标记 => 是否有设置acc_rotation_angles

    IMUTransforms(){
        imu_orientation = "XYZ"; // default
        gyro_bias[0] = gyro_bias[1] = gyro_bias[2] = 0.0; // default
        imu_rotation_angles[0] = imu_rotation_angles[1] = imu_rotation_angles[2] = 0.0;
        flag_imu_rotation_angles = False;
        flag_acc_rotation_angles = False;
    }
    // 是否设置了相关参数 => 有效的转换
    bool has_any() {
        return flag_imu_rotation_angles || flag_acc_rotation_angles;
    }
    // 使用旋转+偏置参数修正向量v
    void transform(tmxyz *v, bool is_acc) {
        v->x += gyro_bias[0];
        v->y += gyro_bias[1];
        v->z += gyro_bias[2];
        if (imu_orientation != "XYZ") {
            orient(v, imu_orientation);
        }
        if (flag_acc_rotation_angles) {
            rotate(v, acc_rotation);
        }
        if (flag_imu_rotation_angles) {
            rotate(v, imu_rotation);
        }
    }
    // 大写XYZ则不变，小写xyz则加负号
    void orient(tmxyz* inp, string ort) {
        if (ort[0] == 'x') {
            inp->x = -inp->x;
        }
        if (ort[1] == 'y') {
            inp->y = -inp->y;
        }
        if (ort[2] == 'z') {
            inp->z = -inp->z;
        }
    }
    void rotate(tmxyz* v, const Rotation3& rt) {
        double vv[3] = { v->x,v->y,v->z };
        rt.transform_vector(vv);
        v->x = vv[0];
        v->y = vv[1];
        v->z = vv[2];
    }
    void set_imu_rotation(double roll_deg, double pitch_deg, double yaw_deg) {
        if (abs(pitch_deg) > 0.0 || abs(roll_deg) > 0.0 || abs(yaw_deg) > 0.0) {
            imu_rotation = Rotation3::from_euler_angles(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, yaw_deg * DEG2RAD);

            //Matrix3 mm = Quat64::from_euler_angles(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, yaw_deg * DEG2RAD).to_rotation_matrix();

            flag_imu_rotation_angles = True;
        }
        else {
            flag_imu_rotation_angles = False;
        }
    }
    void set_acc_rotation(double roll_deg, double pitch_deg, double yaw_deg) {
        if (abs(pitch_deg) > 0.0 || abs(roll_deg) > 0.0 || abs(yaw_deg) > 0.0) {
            imu_rotation = Rotation3::from_euler_angles(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, yaw_deg * DEG2RAD);
            flag_acc_rotation_angles = True;
        }
        else {
            flag_acc_rotation_angles = False;
        }
    }
    
}IMUTransforms;

enum Easing {
    NoEasing, // Linear
    EaseIn,
    EaseOut,
    EaseInOut
};

typedef struct Keyframe {
    int id;
    double value;
    Easing easing;
}Keyframe;


typedef struct KeyframeManager {
    map<KeyframeType, map<int64, Keyframe>> keyframes;
    map<int64, double> gyro_offsets;
    double timestamp_scale;

    bool is_keyframed(KeyframeType typ) const;
    void value_at_gyro_timestamp(double& dv, KeyframeType typ, double timestamp_ms) const;

    void clear() { 
        keyframes.clear();
        gyro_offsets.clear();
        timestamp_scale = 0.0;
    }
    

}KeyframeManager;

typedef struct Dimensions {
    int w, h;
   
    Dimensions() :w(0), h(0) {}
    Dimensions(int _w, int _h) :w(_w), h(_h) {}
}Dimensions;

enum ReadoutDirection {
    TopToBottom = 0,
    BottomToTop = 1,
    LeftToRight = 2,
    RightToLeft = 3,
};

static bool is_horizontal(enum ReadoutDirection rd) {
    return (LeftToRight == rd) || (RightToLeft == rd);
}

static bool is_inverted(enum ReadoutDirection rd) {
    return (BottomToTop == rd) || (RightToLeft == rd);
}

typedef struct CameraParams {
    double RMS_error;
    Matrix3 camera_matrix;
    vector<double> distortion_coeffs;
    double radial_distortion_limit;
}CameraParams;

typedef struct LensProfile {

    LensProfile() {}

    string name;
    string note;
    string calibrated_by;
    string camera_brand;
    string camera_model;
    string lens_model;
    string camera_setting;
    Dimensions calib_dimension;
    Dimensions orig_dimension;
    Dimensions output_dimension;
    double frame_readout_time;
    ReadoutDirection frame_readout_direction;
    double gyro_lpf;
    double input_horizontal_stretch;
    double input_vertical_stretch;
    int num_images;
    double fps;
    double crop; // default 1.0
    bool official;
    bool asymmetrical;
    CameraParams fisheye_params;
    string identifier;
    string calibrator_version;
    string date;
    vector<string> compatible_settings;
    vector<string> sync_settings;
    string distortion_model;
    string digital_lens;
    vector<double> digital_lens_params;
    vector<string> interpolations;
    double focal_length;
    double crop_factor;
    bool global_shutter;
    string path_to_file;
    double optimal_fov;
    bool is_copy;
    double rating;
    string checksum;
    map<int, LensProfile> parsed_interpolations;

    vector<double> get_distortion_coeffs() {
        return fisheye_params.distortion_coeffs;
    }

    Matrix3 get_camera_matrix(int w, int h) {
        Matrix3 m = fisheye_params.camera_matrix;
        if (!asymmetrical) {
            m(0, 2) = calib_dimension.w * 0.50;
            m(1, 2) = calib_dimension.h * 0.50;
        }
        m(0, 0) /= crop;
        m(1, 1) /= crop;
        return m;
    }

    LensProfile get_interpolated_lens_at(double val) const {
        LensProfile cpy;
        if (parsed_interpolations.size() > 0) {
            int64 key = val * 1000000.0;
            if (parsed_interpolations.find(key) != parsed_interpolations.end()) {
                return parsed_interpolations.find(key)->second;
            }

            for (map<int,LensProfile>::const_iterator citr = parsed_interpolations.begin(); citr != parsed_interpolations.end(); citr++) {
                if (citr->first < key) {
                    int t1 = citr->first;
                    LensProfile lp1 = citr->second;
                    citr++;
                    if (citr != parsed_interpolations.end()) {
                        int t2 = citr->first;
                        LensProfile lp2 = citr->second;

                        double time_delta = t2 - t1;
                        double fract = 1.0 * (key - t1) / time_delta;

                        cpy.fisheye_params.camera_matrix(0,0) = lp1.fisheye_params.camera_matrix(0,0) * (1.0 - fract) + lp2.fisheye_params.camera_matrix(0,0) * fract;
                        cpy.fisheye_params.camera_matrix(1,1) = lp1.fisheye_params.camera_matrix(1,1) * (1.0 - fract) + lp2.fisheye_params.camera_matrix(1,1) * fract;
                        cpy.fisheye_params.camera_matrix(0,2) = lp1.fisheye_params.camera_matrix(0,2) * (1.0 - fract) + lp2.fisheye_params.camera_matrix(0,2) * fract;
                        cpy.fisheye_params.camera_matrix(1,2) = lp1.fisheye_params.camera_matrix(1,2) * (1.0 - fract) + lp2.fisheye_params.camera_matrix(1,2) * fract;

                        if (cpy.fisheye_params.distortion_coeffs.size() == lp1.fisheye_params.distortion_coeffs.size() && lp1.fisheye_params.distortion_coeffs.size() == lp2.fisheye_params.distortion_coeffs.size()) {
                            for (int i = 0; i <  lp1.fisheye_params.distortion_coeffs.size(); i++) {
                                cpy.fisheye_params.distortion_coeffs[i] = lp1.fisheye_params.distortion_coeffs[i] * (1.0 - fract) + (lp2.fisheye_params.distortion_coeffs[i] * fract);
                            }
                        }
                        cpy.crop = lp1.crop * (1.0 - fract) + lp2.crop * fract;

                        cpy.focal_length = lp1.focal_length * (1.0 - fract) + lp2.focal_length * fract;

                        cpy.calib_dimension.w = lp1.calib_dimension.w * (1.0 - fract) + lp2.calib_dimension.w;
                        cpy.calib_dimension.h = lp1.calib_dimension.h * (1.0 - fract) + lp2.calib_dimension.h;

                        cpy.input_horizontal_stretch = lp1.input_horizontal_stretch * (1.0 - fract) + lp2.input_horizontal_stretch * fract;
                        cpy.input_vertical_stretch = lp1.input_vertical_stretch * (1.0 - fract) + lp2.input_vertical_stretch * fract;

                    }
                }
            }
        }
        return cpy;
    }

    bool load_from_file(string url) {

        //self.official = true;

        //if self.calibrator_version.is_empty() || self.fisheye_params.camera_matrix.is_empty() || self.calib_dimension.w <= 0 || self.calib_dimension.h <= 0 {
        //    return Err(crate::GyroflowCoreError::InvalidData);
        // }
        return true;
    }

}LensProfile;


enum BackgroundMode {
    SolidColor = 0,
    RepeatPixels = 1,
    MirrorPixels = 2,
    MarginWithFeather = 3,
};

// 畸变模型类型
enum DistortionModel_Kind {
    none,
    // Physical lenses
    OpenCVFisheye,
    OpenCVStandard,
    Poly3,
    Poly5,
    PtLens,
    Insta360,
    Sony,
    // Digital lenses (ie. post-processing)
    GoProSuperview,
    GoProHyperview,
    DigitalStretch
};


//TODO:移植以下函数代码
static float2 Poly3_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 Poly5_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 PtLens_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 Insta360_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 Sony_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 GoProSuperview_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 GoProHyperview_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }
static float2 DigitalStretch_distort_point(float x, float y, float w, const KernelParams& params) { return float2(x, y); }

//TODO:移植以下函数代码
static float2 Poly3_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 Poly5_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 PtLens_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 Insta360_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 Sony_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 GoProSuperview_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 GoProHyperview_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }
static float2 DigitalStretch_undistort_point(float x, float y, const KernelParams& params) { return float2(x, y); }

// TODO: 没用到先不移植
static double Poly3_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double Poly5_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double PtLens_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double Insta360_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double Sony_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double GoProSuperview_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double GoProHyperview_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }
static double DigitalStretch_distortion_derivative(double theta, const double* k, int klen) { return 0.0; }

typedef struct DistortionModel {
    DistortionModel_Kind kind; // 不同类型的畸变模型调用不同的函数矫正坐标

    static DistortionModel_Kind from_name(string model) {
        if (model == "OpenCV_Fisheye") return OpenCVFisheye;
        else if (model == "OpenCV_Standard")return OpenCVStandard;
        else if (model == "Poly3")return Poly3;
        else if (model == "Poly5")return Poly5;
        else if (model == "PtLens")return PtLens;
        else if (model == "Insta360")return Insta360;
        else if (model == "Sony")return Sony;
        else if (model == "GoProSuperview")return GoProSuperview;
        else if (model == "GoProHyperview")return GoProHyperview;
        else if (model == "DigitalStretch")return DigitalStretch;
        else return none;
    }
    
    static float2 lens_distort_point(DistortionModel_Kind typd, float x, float y, float w, const KernelParams& params) {
        switch (typd) {
        case OpenCVFisheye:
            return  OpenCVFisheye::distort_point(x, y, w, params);
            break;
        case OpenCVStandard:
            return OpenCVStandard::distort_point(x, y, w, params);
            break;
        case Poly3:
            return Poly3_distort_point(x, y, w, params);
            break;
        case Poly5:
            return Poly5_distort_point(x, y, w, params);
            break;
        case PtLens:
            return PtLens_distort_point(x, y, w, params);
            break;
        case Insta360:
            return Insta360_distort_point(x, y, w, params);
            break;
        case Sony:
            return Sony_distort_point(x, y, w, params);
            break;
        case GoProSuperview:
            return GoProSuperview_distort_point(x, y, w, params);
            break;
        case GoProHyperview:
            return GoProHyperview_distort_point(x, y, w, params);
            break;
        case DigitalStretch:
            return DigitalStretch_distort_point(x, y, w, params);
            break;
        default:
            return float2(0.0, 0.0);
        }
    }

    static float2 lens_undistort_point(DistortionModel_Kind typd, float x, float y, const KernelParams& params) {
        switch (typd) {
        case OpenCVFisheye:
            return OpenCVFisheye::undistort_point(float2(x, y), params);
            break;
        case OpenCVStandard:
            return OpenCVStandard::undistort_point(float2(x, y), params);
            break;
        case Poly3:
            return Poly3_undistort_point(x, y, params);
            break;
        case Poly5:
            return Poly5_undistort_point(x, y, params);
            break;
        case PtLens:
            return PtLens_undistort_point(x, y, params);
            break;
        case Insta360:
            return Insta360_undistort_point(x, y, params);
            break;
        case Sony:
            return Sony_undistort_point(x, y, params);
            break;
        case GoProSuperview:
            return GoProSuperview_undistort_point(x, y, params);
            break;
        case GoProHyperview:
            return GoProHyperview_undistort_point(x, y, params);
            break;
        case DigitalStretch:
            return DigitalStretch_undistort_point(x, y, params);
            break;
        default:
            return float2(0.0, 0.0);
        }
    }

    static double distortion_derivative(double delta, const vector<double>& k, DistortionModel_Kind typd) {

        switch (typd) {
        case OpenCVFisheye:
            return OpenCVFisheye::distortion_derivative(delta, k.data(), k.size());
            break;
        case OpenCVStandard:
            return OpenCVStandard::distortion_derivative(delta, k.data(), k.size());
            break;
        case Poly3:
            return Poly3_distortion_derivative(delta, k.data(), k.size());
            break;
        case Poly5:
            return Poly5_distortion_derivative(delta, k.data(), k.size());
            break;
        case PtLens:
            return PtLens_distortion_derivative(delta, k.data(), k.size());
            break;
        case Insta360:
            return Insta360_distortion_derivative(delta, k.data(), k.size());
            break;
        case Sony:
            return Sony_distortion_derivative(delta, k.data(), k.size());
            break;
        case GoProSuperview:
            return GoProSuperview_distortion_derivative(delta, k.data(), k.size());
            break;
        case GoProHyperview:
            return GoProHyperview_distortion_derivative(delta, k.data(), k.size());
            break;
        case DigitalStretch:
            return DigitalStretch_distortion_derivative(delta, k.data(), k.size());
            break;
        default:
            return 0.0;
        }
    }
    
    static double fn_radial_distortion_limit(const vector<double>& k, DistortionModel_Kind em) {
        double max_theta = M_PI * 0.5;
        double low = 0.0;
        double high = max_theta;
        double tolerance = 1e-4;

        while (high - low > tolerance) {
            double mid = (low + high) / 2.0;
            double deriv = distortion_derivative(mid, k, em); // deriv of different
            if (deriv > 0.0) {
                low = mid;
            }
            else {
                high = mid;
            }
        }

        double theta_max = (low + high) / 2.0;
        if (abs(theta_max - max_theta) > 0.001) {
            return tan(theta_max);
        }
        else {
            return DBL_MAX; // no limit
        }
    }

}DistortionModel;


typedef struct CameraIdentifier {
    string brand;
    string model;
    string lens_model;
    string lens_info;
    double focal_length;
    string camera_setting;
    double fps;
    int video_width;
    int video_height;
    string additional;
    string identifier;
    // 增加成员变量，放置相机参数
    bool use_opencv_fisheye;
    double camera_matrix[9];
    double camera_coff[4], RMS_error;
    int2 output_dimension;
    double frame_readout_time;
    double input_horizontal_stretch;
    double input_vertical_stretch;
    ReadoutDirection frame_readout_direction;
    
    static CameraIdentifier from_telemetry_parser(string url, int video_width, int video_height, double fps);

}CameraIdentifier;

typedef struct LensParams {
    float focal_length; // millimeters
    int pixel_pitch[2]; // nanometers
    int sensor_size_px[2]; // pixels
    float capture_area_origin[2];// pixels
    float capture_area_size[2]; // pixels
    float pixel_focal_length;// pixels
    vector<double> distortion_coefficients;

    //TODO: default
    LensParams() {
        focal_length = 1.0;
        pixel_pitch[0] = pixel_pitch[1] = 1.0;
        sensor_size_px[0] = sensor_size_px[1] = 1.0;
        capture_area_origin[0] = capture_area_origin[1] = 1.0;
        capture_area_size[0] = capture_area_size[1] = 1.0;
        pixel_focal_length = 1.0;
    }

}LensParams;

typedef struct CatmullRom {
    vector<float> poz;
    vector<Vector3> val;
    void add_point(double position, Vector3 value) {
        poz.push_back(position);
        val.push_back(value);
    }
    CatmullRom() {} 
    Vector3 interpolate(double t){
        if (poz.size() < 2) {
            return Vector3(); // None
        }
        int lower = search_lower_cp(t);
        
        Vector3 lower_val = val[lower];
        Vector3 next_val  = val[lower + 1];

        double k = normalize(t, lower_val.x, next_val.x);
         
        Vector3 lower2_val;
        if (lower <= 0) {
            lower2_val = lower_val * 2.0 - next_val;
        }
        else {
            lower2_val = val[lower - 1];
        };

        Vector3 next2_val;
        if ((lower + 2) >= poz.size()) {
            next2_val = next_val * 2.0 - lower_val;
        }
        else {
            next2_val = val[lower + 2];
        }

        return catmull_rom(
            k,
            lower2_val,
            lower_val,
            next_val,
            next2_val
        );
    }

    int search_lower_cp(double t) {
        int len = poz.size();
        if (len < 2 || isnan(t)) {
            return -1;
        }
        for (int i = 0; i < poz.size() - 1; i++) {
            if (poz[i] >= t && poz[i + 1] <= t)
            {
                return i;
            }
        }
        return -1;

        /*
        match self
            .points
            .binary_search_by(| key | key.0.partial_cmp(&t).unwrap())
        {
            Err(i) if i >= len = > None,
                Err(0) = > None,
                Err(i) = > Some(i - 1),
                Ok(i) if i == len - 1 = > None,
                Ok(i) = > Some(i),
        }
        */
    }

    double normalize(double v, double start, double end){
        return (v - start) / (end - start);
    }

    Vector3 catmull_rom(double t, Vector3 x, Vector3 a, Vector3 b, Vector3 y) {
        return ((((a * 3.0 - x) - b * 3.0) + y) * 0.5) * t * t * t
            + ((b - x) * 0.5) * t
            + a
            + (((b * 4.0 + a * -5.0 + x + x) - y) * 0.5) * t * t;
    }
}CatmullRom;


typedef struct CameraStabData {
    double offset;
    int sensor_size[2];
    float crop_area[4];
    int pixel_pitch[2];
    CatmullRom ibis_spline; // splines::CatmullRom<nalgebra::Vector3<f64>>,
    CatmullRom ois_spline;  // splines::CatmullRom<nalgebra::Vector3<f64>>
}CameraStabData;

typedef struct BivariateSpline {
    int2 grid_size;
    BivariateSpline(int _w, int _h) :grid_size(_w, _h) {}

    void cubic_spline_coefficients(const vector<double>& mesh, int step, int offset, double size, int n, vector<double>& a, vector<double>& b, vector<double>& c, vector<double>& d, vector<double>& alpha, vector<double>& mu, vector<double>& z) {
        double h = 1.0 * size / (n - 1);
        double inv_h = 1.0 / h;
        double three_inv_h = 3.0 * inv_h;
        double h_over_3 = h / 3.0;
        double inv_3h = 1.0 / (3.0 * h);

        for (int i = 0; i < n; i++) {
            a[i] = mesh[(i + offset) * step];
        }
        for (int i = 1; i < n - 1; i++) {
            alpha[i] = three_inv_h * (a[i + 1] - 2.0 * a[i] + a[i - 1]);
        }

        mu[0] = 0.0;
        z[0] = 0.0;
        for (int i = 1; i < n - 1; i++) {
            mu[i] = 1.0 / (4.0 - mu[i - 1]);
            z[i] = (alpha[i] * inv_h - z[i - 1]) * mu[i];
        }

        c[n - 1] = 0.0;
        for (int j = 0; j < n - 1; j++) {  //for j in(0..n - 1).rev() {
            c[j] = z[j] - mu[j] * c[j + 1];
            b[j] = (a[j + 1] - a[j]) * inv_h - h_over_3 * (c[j + 1] + 2.0 * c[j]);
            d[j] = (c[j + 1] - c[j]) * inv_3h;
        }
    }

    double cubic_spline_interpolate(const vector<double>& a, const vector<double>& b, const vector<double>& c, const vector<double>& d, int n, double x, double size) {
        int i = max(0, min((n - 2), int((n - 1.0) * x / size)));
        double dx = x - size * i / (n - 1);
        return a[i] + b[i] * dx + c[i] * dx * dx + d[i] * dx * dx * dx;
    }

#define MAX_GRID_SIZE 9
    double interpolate(double size_x, double size_y, const vector<double>& mesh, int mesh_offset, double x, double y) {
        vector<double> intermediate_values(MAX_GRID_SIZE); // fill zero
        vector<double> a(MAX_GRID_SIZE);
        vector<double> b(MAX_GRID_SIZE);
        vector<double> c(MAX_GRID_SIZE);
        vector<double> d(MAX_GRID_SIZE);
        vector<double> alpha(MAX_GRID_SIZE - 1);
        vector<double> mu(MAX_GRID_SIZE);
        vector<double> z(MAX_GRID_SIZE);

        for (int i = 0; i < MAX_GRID_SIZE; i++) {
            intermediate_values[i] = 0.0;
            a[i] = 0.0;
            b[i] = 0.0;
            c[i] = 0.0;
            d[i] = 0.0;
            alpha[i] = 0.0;
            mu[i] = 0.0;
            z[i] = 0.0;
        }

        int i = max(0, min(grid_size.x - 2, int((grid_size.x - 1.0) * x / size_x)));
        double dx = x - size_x * i / (grid_size.x - 1);
        double dx2 = dx * dx;
        double gs = grid_size.y;
        double block = gs * 4;
        double offs = 9 + gs * gs * 2 + (block * gs * mesh_offset) + i;

        for (int j = 0; j < grid_size.y; y++) {
            intermediate_values[j] = mesh[offs + (gs * 0) + (j * block)]
                + mesh[offs + (gs * 1) + (j * block)] * dx
                + mesh[offs + (gs * 2) + (j * block)] * dx2
                + mesh[offs + (gs * 3) + (j * block)] * dx2 * dx;
            // Self::cubic_spline_coefficients(&mesh[9 + mesh_offset..], 2, j * self.grid_size.0, size_x, self.grid_size.0, &mut a, &mut b, &mut c, &mut d, &mut alpha, &mut mu, &mut z);
            // intermediate_values[j] = Self::cubic_spline_interpolate(&a, &b, &c, &d, self.grid_size.0, x, size_x, i, dx);
        }

        cubic_spline_coefficients(intermediate_values, 1, 0, size_y, grid_size.y, a, b, c, d, alpha, mu, z);

        return cubic_spline_interpolate(a, b, c, d, grid_size.y, y, size_y);
    }
}BivariateSpline;



typedef struct FileMetadata {
    string imu_orientation;
    vector<TimeIMU> raw_imu;
    TimeQuat quaternions;
    TimeVec gravity_vectors;
    TimeQuat  image_orientations;
    string detected_source;
    double frame_readout_time;
    ReadoutDirection frame_readout_direction;
    double frame_rate;
    CameraIdentifier camera_identifier;
    string lens_profile;
    map<int, double> lens_positions;
    map<int, LensParams> lens_params;
    double digital_zoom;
    bool has_accurate_timestamps;
    string additional_data;
    vector<double> per_frame_time_offsets;
    vector<CameraStabData> camera_stab_data;
    vector<vector<double>> mesh_correction_d; // mesh_correction : Vec<(Vec<f64>, Vec<f32>)>
    vector<vector<float>> mesh_correction_f;

    void default_value() { // 设定默认值

    }

    bool has_motion() {
        return raw_imu.size() > 0 || quaternions.size() > 0;
    }

}FileMetadata;


typedef struct ComplementaryIntegrator {
    static TimeQuat integrate(const vector<TimeIMU>& imu_data, double duration_ms);
}ComplementaryIntegrator;

typedef struct VQFIntegrator {
    static TimeQuat integrate(const vector<TimeIMU>& imu_data, double duration_ms);
}VQFIntegrator;

typedef struct SimpleGyroIntegrator {
    static TimeQuat integrate(const vector<TimeIMU>& imu_data, double duration_ms);
}SimpleGyroIntegrator;

typedef struct SimpleGyroAccelIntegrator {
    static TimeQuat integrate(const vector<TimeIMU>& imu_data, double duration_ms);
}SimpleGyroAccelIntegrator;

typedef struct MahonyIntegrator {
    static TimeQuat integrate(const vector<TimeIMU>& imu_data, double duration_ms) { TimeQuat ret;  return ret; }// TODO: 暂未移植
}MahonyIntegrator;

typedef struct MadgwickIntegrator {
    static TimeQuat integrate(const vector<TimeIMU>& imu_data, double duration_ms) { TimeQuat ret;  return ret; } // TODO: 暂未移植
}MadgwickIntegrator;


typedef struct FileLoadOptions {
    int sample_index;
    FileLoadOptions(int idx) :sample_index(idx) {}
}FileLoadOptions;

// 前置声明，定义在后面
struct SmoothingAlgorithm;
struct HorizonLock;
struct ComputeParams;

typedef struct GyroSource {
    string file_load_options;
    double duration_ms;
    vector<TimeIMU> raw_imu;
    IMUTransforms imu_transforms;
    int integration_method;
    TimeQuat quaternions;
    TimeQuat smoothed_quaternions;
    bool use_gravity_vectors;
    int horizon_lock_integration_method;
    double3 max_angles; // (pitch, yaw, roll) in deg
    int smoothing_status;
    bool prevent_recompute;
    FileMetadata file_metadata; //  ReadOnlyFileMetadata
    map<int64, double> offsets;  // <microseconds timestamp, offset in milliseconds>
    map<int64, double> offsets_linear; // <microseconds timestamp, offset in milliseconds> - linear fit
    map<int64, double> offsets_adjusted; // <timestamp + offset, offset>
    string file_url;


    Quat64 quat_at_timestamp(TimeQuat& quats, double timestamp_ms);
    static double offset_at_timestamp(const map<int64, double>& offsets, double timestamp_ms);
    Quat64 org_quat_at_timestamp(double timestamp_ms);
    Quat64 smoothed_quat_at_timestamp(double timestamp_ms);
    double offset_at_video_timestamp(double timestamp_ms);
    double offset_at_gyro_timestamp(double timestamp_ms);

    static FileMetadata parse_telemetry_file(string url, FileLoadOptions options, int2 size, double fps);
    
    bool load_from_telemetry(string url_csv, FileMetadata& fm);

    void apply_transforms();
    void integrate();

    void recompute_smoothness(TimeQuat& smoothed_quaternions, double3& max_angles, SmoothingAlgorithm& alg, HorizonLock& horizon_lock, const ComputeParams& compute_params);
    
    void adjust_offsets();

    map<int64,double2> get_offsets_plus_linear();

    void remove_offsets_near(int64 ts, double range_ms);

    void set_offset(int64 timestamp_us, double offset_ms);

    map<int64, double> get_offsets() {
        return offsets;
    }
    void clear_offsets() {
        offsets.clear();
        offsets_adjusted.clear();
    }
    void clear() {
        quaternions.clear();
        smoothed_quaternions.clear();
        raw_imu.clear();
        imu_transforms.imu_rotation.setNone();
        imu_transforms.acc_rotation.setNone();
        imu_transforms.imu_lpf = 0.0;
        file_metadata.default_value(); // 设定默认值
        clear_offsets();
    }

    bool has_motion() {
        return file_metadata.has_motion();
    }
    
}GyroSource;

typedef struct Lshift {
    double sx, sy, ra, ox, oy;
    Lshift(double _sx, double _sy, double _ra, double _ox, double _oy) :sx(_sx), sy(_sy), ra(_ra), ox(_ox), oy(_oy) {}
}Lshift;

typedef struct Lmatrices {
    Matrix3 m;
    double sx, sy, ra, ox, oy;
    Lmatrices() {}
    Lmatrices(Matrix3 _m, double _sx, double _sy, double _ra, double _ox, double _oy) :m(_m), sx(_sx), sy(_sy), ra(_ra), ox(_ox), oy(_oy){}
}Lmatrices;


typedef struct ComputeParams {
    GyroSource gyro;
    vector<double> fovs;
    vector<double> minimal_fovs;
    KeyframeManager keyframes;
    LensProfile lens;
    vector<double> camera_diagonal_fovs;
    int frame_count;
    double fov_scale;
    bool fov_overview;
    bool show_safe_area;
    int width;
    int height;
    int output_width;
    int output_height;
    double video_rotation;
    double lens_correction_amount;
    double light_refraction_coefficient;
    double video_speed;
    bool video_speed_affects_smoothing;
    bool video_speed_affects_zooming;
    bool video_speed_affects_zooming_limit;
    float4 background;
    BackgroundMode background_mode;
    double background_margin;
    double background_margin_feather;
    double frame_readout_time;
    ReadoutDirection frame_readout_direction;
    vector<double2> trim_ranges;
    double scaled_fps;
    double scaled_duration_ms;
    double adaptive_zoom_window;
    double2 adaptive_zoom_center_offset;
    int adaptive_zoom_method;
    double3 additional_rotation;
    double3 additional_translation;
    bool framebuffer_inverted;
    bool suppress_rotation;
    float fov_algorithm_margin;
    vector <double> smoothing_fov_limit_per_frame;
    double max_zoom;
    int max_zoom_iterations;
    bool zooming_debug_points;
    DistortionModel_Kind  distortion_model;
    DistortionModel_Kind  digital_lens;
    vector<double> digital_lens_params;

    void calculate_camera_fovs();
     

}ComputeParams;


static double timestamp_at_frame(int frame, double fps) { return frame * 1000.0 / fps; }
 
typedef struct FrameTransform {
public:
    static double get_frame_readout_time(const ComputeParams& params, bool can_invert, double timestamp_ms, FileMetadata& file_metadata);
    static Matrix3 get_new_k(const ComputeParams& params, Matrix3 camera_matrix, double fov);
    static double get_fov(const ComputeParams& params, int frame, bool use_fovs, double timestamp_ms, bool for_ui);
    static void get_lens_data_at_timestamp(Matrix3& camera_matrix, vector<double>& distortion_coeffs, double& radial_distortion_limit,
        double& input_horizontal_stretch, double& input_vertical_stretch, double& focal_length,
        const ComputeParams& params, double timestamp_ms);

    static FrameTransform at_timestamp(const ComputeParams& params, double timestamp_ms, int frame);

    static void at_timestamp_for_points(Matrix3& scaled_k, vector<double>& distortion_coeffs, Matrix3& new_k, vector<Matrix3>& rotations,
        vector<Lshift>& shifts, vector<double>& mesh_correction, const ComputeParams& params, vector<float2>& points, double timestamp_ms, int frame, bool use_fovs);

    // 一个无效的结构体(在链表中找不到时返回一个无效结构体)
    static FrameTransform none() {
        FrameTransform ft;
        ft.valid = false;
        return ft;
    }
    bool is_none() { return valid != true; }
    FrameTransform():valid(true){
    }

    vector<Lmatrices> matrices;
    KernelParams  kernel_params;
    float fov;
    float minimal_fov;
    float focal_length;
    vector<float> mesh_data;
    bool valid;
}FrameTransform;
 
const int KernelParamsFlags_FIX_COLOR_RANGE = 1 << 0; // 1
const int KernelParamsFlags_HAS_DIGITAL_LENS = 1 << 1; // 2
const int KernelParamsFlags_FILL_WITH_BACKGROUND = 1 << 2; // 4
const int KernelParamsFlags_DRAWING_ENABLED = 1 << 3; // 8
const int KernelParamsFlags_HORIZONTAL_RS = 1 << 4; // 16, right-to-left or left-to-right rolling shutter
const int KernelParamsFlags_HAS_SOURCE_RECT = 1 << 5; // 32
const int KernelParamsFlags_HAS_OUTPUT_RECT = 1 << 6; // 64
const int KernelParamsFlags_FRAMEBUFFER_INVERTED = 1 << 7; // 128
const int KernelParamsFlags_HAS_IBIS_DATA = 1 << 8; // 256
const int KernelParamsFlags_HAS_MESH_DATA = 1 << 9; // 512
const int KernelParamsFlags_HAS_FPD_DATA = 1 << 10; // 1024
const int KernelParamsFlags_ANY_UNDERWATER = 1 << 11; // 2048

typedef struct KernelParamsFlags{
    int flags;
    KernelParamsFlags() :flags(0) {}
    void set(int f, bool cond) {
        if (cond) {
            flags |= f;
        }
        else {
            flags &= ~f;
        }
    }
    bool contains(int f) {
        return flags & f;
    }
    int bits() {
        return flags;
    }
}KernelParamsFlags;

enum Interpolation {
    Bilinear = 2,
    Bicubic = 4,
    Lanczos4 = 8,
    RobidouxSharp = 10,
    Robidoux = 11,
    Mitchell = 12,
    iCatmullRom = 13
};

enum BackendType {
    None,
    OpenCL,
    Wgpu,
    Cpu
};

typedef unsigned char uint8;

typedef struct DrawCanvas {
    int width;
    int height;
    int output_width;
    int output_height;
    int scale;
    bool has_any_pixels;
    uint8* buffer;
    int buffer_len;
    bool drawing_cleared;  // AtomicBool
    DrawCanvas() {}
    DrawCanvas(int _w, int _h, int _ow, int _oh, int _sz, bool _has) :
        width(_w), height(_h), output_width(_ow), output_height(_oh), scale(_sz), has_any_pixels(_has), buffer(NULL), drawing_cleared(true)
    {}
    int2 get_size() {
        int w = max(width,  output_width) / max(1,scale);
        int h = max(height, output_height) / max(1, scale);
        return int2(w, h);
    }
    static DrawCanvas newD(int width, int height, int output_width, int output_height, double scale)
    {
        scale = max(1.0, scale);
        double area = max(width, output_width) * max(height, output_height);
        int size = area / scale;
        if (size % 16 != 0) { // Align to 16 bytes (for wgpu)
            size += 16 - size % 16;
        }
        return DrawCanvas(width, height, output_width, output_height, scale, false);
    }
    int get_buffer_len() {
        return buffer_len;
    }
    uint8* get_buffer() {
        return buffer;
    }
    void clear() {
        // todo: buffer如何操作?
        //buffer.fill(0);
        has_any_pixels = false;
    }
}DrawCanvas;

enum BufferSource {
    buf_None,
    buf_Cpu,
    buf_OpenCL,
    buf_DirectX11,
    buf_OpenGL,
    buf_Vulkan,
    buf_Metal,
    buf_MetalBuffer,
    buf_CUDABuffer
};

typedef struct BufferDescription {
    int3 size; // width, height, stride
    int4 rect; // x, y, width, height
    float rotation;// pixels rotation in degrees
    uint8 *data;
    BufferSource typd;
    bool texture_copy;
    string get_checksum() const {
        // hash of buffer
        char buf[256];
        sprintf_s(buf,256,"typd%d_w%d_h%d_stride%d_rect%d_%d_%d_%d",(int)typd,size.x,size.y,size.z,rect.x, rect.y, rect.w, rect.h);
        return string(buf);
    }

}BufferDescription;

typedef struct Buffers {
    BufferDescription input;
    BufferDescription output;
    string get_checksum() const {
        // hash of buffer
        return input.get_checksum() + output.get_checksum();
    }
    BufferSource buffer_typd() const { // cpu / cl / gl
        assert(input.typd == output.typd);
        return input.typd;
    }
}Buffers;


bool undistort_image_cpu(int I, const Buffers& buffers, const KernelParams& params, DistortionModel distortion_model, DistortionModel digital_lens, const vector<Lmatrices>& matrices, uint8* drawing, const vector<float>& mesh_data);

// CL实现像素旋转及采样
typedef struct StabCL{

    bool init(const KernelParams& kp, string name, DistortionModel_Kind dm, DistortionModel_Kind dl, const Buffers& buf, int canvas_len);
    
    bool undistort_image(const Buffers& bfs, const FrameTransform& ft, uint8* buf);

    void deinit();
}StabCL;

// GL实现像素旋转及采样
typedef struct StabGL {

    bool init(const KernelParams& kp, string name, DistortionModel_Kind dm, DistortionModel_Kind dl, const Buffers& buf, int canvas_len);

    bool undistort_image(const Buffers& bfs, const FrameTransform& ft, uint8* buf);
     
    void deinit();
}StabGL;


enum GyroflowCoreError {
    NoError=0,
    NoStabilizationData,
    BufferTooSmall,
    SizeTooSmall,
    SizeMismatch,
    InvalidStride,
    InputBufferEmpty,
    OutputBufferEmpty,
    NoCachedWgpuInstance,
    UnsupportedFormat,
    InvalidData,
    JSONError,
    FilesystemError,
    IOError,
    Unknown
};


float2 lens_undistort(float2 point, const KernelParams& params, int distortion_model);
float2 lens_distort(float3 point, const KernelParams& params, int distortion_model);
float2 digital_lens_undistort(float2 point, const KernelParams& params, int digital_distortion_model);
float2 digital_lens_distort(float3 point, const KernelParams& params, int digital_distortion_model);

typedef struct Stabilization {
    map<int64, FrameTransform> stab_data;
    int2 size;        // width, height
    int2 output_size; // width, height
    Interpolation interpolation;
    KernelParamsFlags kernel_flags;
    StabCL cl;
    StabGL wgpu;
    BackendType initialized_backend;
    int initialized_backend_hash;
    ComputeParams compute_params;
    DrawCanvas drawing;
    int pending_device_change;
    int pending_device_dev;
    bool share_wgpu_instances;
    bool cache_frame_transform;
    string next_backend;

    void set_compute_params(const ComputeParams& params);
    KernelParamsFlags get_kernel_flags(int frame, const Buffers& buffers);
    FrameTransform get_frame_transform_at(int64 timestamp_us, int frame, const Buffers& buffers);
    int4 get_rect(const BufferDescription& desc);
    void ensure_stab_data_at_timestamp(int64 timestamp_us, int frame, const Buffers& buffers, bool is_pixel_normalized);
    string get_current_key(const Buffers& buffers);
    int get_current_checksum(const Buffers& buffers);
    void init_size(int2 iSize, int2 oSize);
    void clear_stab_data();
    FrameTransform get_undistortion_data(int64 timestamp_us);
    vector<string> list_devices();
    void set_device(int i);
    bool update_device(int i, const Buffers& buffers);
    void init_backends(int64 timestamp_us, int frame, const Buffers& buffers);
    void ensure_ready_for_processing(int64 timestamp_us, int frame, const Buffers& buffers);
    GyroflowCoreError process_pixels(int64 timestamp_us, int frame, const Buffers& buffers, FrameTransform frame_transform);

    bool undistort_image_cpu_spirv(const Buffers& buffers, const KernelParams& params, DistortionModel_Kind distortion_model, DistortionModel_Kind digital_lens, const vector<Lmatrices>& matrices, uint8* drawing);

    // cpu version
    static bool undistort_image_cpu(int I, const Buffers& buffers, const KernelParams& params, DistortionModel_Kind distortion_model, DistortionModel_Kind digital_lens, const vector<Lmatrices>& matrices, uint8* drawing, const vector<float>& mesh_data);
    static void remap_colorrange(float4& px, bool is_y);
    static float2 rotate_point(float2 pos, float angle, float2 origin, float2 origin2);
    static float2 affine_bbox(float4 jac);
    static float3 clamped_ellipse(float4 jac);
    static float4 sample_input_at(int I, float2 uv, float4 jac, const uint8* input, const KernelParams& params, float4 bg, uint8* _drawing);
    static float2 undistort_coord(float2 out_pos, const KernelParams& params, const vector<Lmatrices>& matrices, DistortionModel_Kind distortion_model, DistortionModel_Kind digital_lens, float r_limit_sq, const vector<double>& mesh_data, float2& out_c, float2& out_f);
    static float bc2(float x, const KernelParams& params);
    static vector<float2> undistort_points(vector<float2>& distorted, Matrix3 camera_matrix, const vector<double>& distortion_coeffs, Matrix3 rotation, Matrix3 p, const vector<Matrix3>& rot_per_point, const ComputeParams& params, double lens_correction_amount, double timestamp_ms, const vector<Lshift>& shift_per_point, const vector<double>& mesh);
    static vector<float2> undistort_points_with_rolling_shutter(vector<float2>& distorted, double timestamp_ms, int frame, const ComputeParams& params, double lens_correction_amount, bool use_fovs);
    static vector<float2> undistort_points_for_optical_flow(vector<float2>& distorted, int64 timestamp_us, const ComputeParams& params, int2 points_dims);

    static double2 interpolate_mesh(double x, double y, double2 size, const vector<double>& mesh);
    static float2 rotate_and_distort(float2 pos, int idx, const KernelParams& params, const vector<Lmatrices>& matrices, DistortionModel_Kind distortion_model, DistortionModel_Kind digital_lens, float r_limit_sq, const vector<double>& mesh_data);


    // gpu version
    //float get_mtrx_param(float _size_for_rs, Lmatrices matrices, int _sampler, int row, int idx);
    //float2 rotate_and_distort(float2 pos, int idx, const KernelParams& params, Lmatrices matrices, int sampler, int distortion_model, int digital_distortion_model, int flags);

}Stabilization;

typedef struct ProcessedInfo {
    double fov;
    double minimal_fov;
    double focal_length;
    string backend;
}ProcessedInfo;

static int frame_at_timestamp(double timestamp_ms, double fps)
{
    int frame = round(timestamp_ms * (fps / 1000.0));
    return frame;
}

static void value_at_video_timestamp(double& fs, const KeyframeManager& kfm, KeyframeType typ, double tms)
{
    if (kfm.keyframes.find(typ) == kfm.keyframes.end()) {
        return;
    }

    map<int64, Keyframe> kf = kfm.keyframes.find(typ)->second;
    int ims = kfm.timestamp_scale * 1000.0 * tms;
    // find ims
    if (kf.find(ims) != kf.end()) {
        fs = kf.find(ims)->second.value;
    }
    else {
        // interpol
        for (map<int64, Keyframe>::const_iterator citr = kf.begin(); citr != kf.end(); citr++) {
            if (citr->first <= ims) {
                int t1 = citr->first;
                double d1 = citr->second.value;
                // next
                citr++;
                if (citr != kf.end()) {
                    // interpol between [citr, citr+1]
                    int t2 = citr->first;
                    double d2 = citr->second.value;
                    double alp = 1.0 * (ims - t1) / (t2 - t1);

                    // update
                    fs = d1 * (1.0 - alp) + d2 * alp;
                }
                break; // stop for_map
            }
        }
    }
}


static double map_coord(double x, double in_min, double in_max, double out_min, double out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

typedef struct DefaultAlgo {
    double smoothness;
    double smoothness_pitch;
    double smoothness_yaw;
    double smoothness_roll;
    bool per_axis;
    bool second_pass;
    bool trim_range_only;
    double time_constant;
    double max_smoothness;
    double alpha_0_1s;
    DefaultAlgo() {
        smoothness = 0.5;
        smoothness_pitch = 0.5;
        smoothness_yaw = 0.5;
        smoothness_roll = 0.5;
        per_axis = false;
        second_pass = true;
        trim_range_only = true;
        time_constant = 0.25;
        max_smoothness = 1.0;
        alpha_0_1s = 0.1;
    }
}DefaultAlgo;


typedef double (cb_fn)(double, double);

typedef struct SmoothingAlgorithm {
    DefaultAlgo default_alg;

    void set_parameter(string name, double val) {
        if (name == "smoothness") { default_alg.smoothness = val; }
        if (name == "smoothness_pitch") { default_alg.smoothness_pitch = val; }
        if (name == "smoothness_yaw") { default_alg.smoothness_yaw = val; }
        if (name == "smoothness_roll") { default_alg.smoothness_roll = val; }
        if (name == "per_axis") { default_alg.per_axis = val > 0.1; }
        if (name == "trim_range_only") { default_alg.trim_range_only = val > 0.1; }
        if (name == "time_constant") { default_alg.time_constant = val; }
        if (name == "max_smoothness") { default_alg.max_smoothness = val; }
        if (name == "alpha_0_1s") { default_alg.alpha_0_1s = val; }
    }
    TimeQuat smooth(const TimeQuat& quats, double duration_ms, const ComputeParams& compute_params); 
    map<int64, double> get_keyframed_param(const KeyframeManager& keyframes, const ComputeParams& compute_params, const TimeQuat& tq, KeyframeType typ, double def, cb_fn cb, double sample_rate);
    
}SmoothingAlgorithm;


typedef struct Algs {
    std::vector<SmoothingAlgorithm> alg;
}Algs;

typedef struct HorizonLock {
    bool lock_enabled;
    double horizonlockpercent;
    double horizonroll;
    HorizonLock() {
        lock_enabled = false;
        horizonlockpercent = 100.0;
        horizonroll = 0.0;
    }
    void set_horizon(double lock_percent, double roll);
    void lock(TimeQuat& quats, const TimeQuat& org_quats, TimeVec grav, bool use_grav, int _int_method, const ComputeParams& compute_params);
    void interpolate_gravity_vector(Vector3& vv, const TimeVec& gravs, int64 timestamp_us);
    
}HorizonLock;

typedef struct Smoothing {
    Algs algs;
    int current_id;
    HorizonLock horizon_lock;
    double time_constant; // add-dm-2-22
    int current_smooth_alg_idx; //add-dm-2-24

    static TimeQuat get_trimmed_quats(const TimeQuat& quats, double duration_ms, bool trim_range_only, const vector<double2>& trim_ranges);

    // -> (pitch, yaw, roll) in deg
    static double3 get_max_angles(const TimeQuat& quats, TimeQuat& smoothed_quats, const ComputeParams& params);

}Smoothing;

enum OpticalFlowMethod {

};


typedef vector<float2> OpticalFlowPoints;
typedef pair<pair<int64, OpticalFlowPoints>, pair<int64, OpticalFlowPoints>>  OpticalFlowPairWithTs;
typedef struct FrameResult {
    OpticalFlowMethod of_method;
    int frame_no;
    int64 timestamp_us;
    int64 gyro_timestamp_us;
    int2 frame_size;
    Rotation3 rotation;
    Quat64 quat;
    Vector3 euler;
    map<int, OpticalFlowPairWithTs>optical_flow;
}FrameResult;

typedef struct PoseEstimator {
    map<int64, FrameResult > sync_results;
    map<int64, TimeIMU>estimated_gyro;
    TimeQuat estimated_quats;
    int lpf;
    int every_nth_frame;
    int pose_method;
    int offset_method;

    void detect_features(int frame_no, int64 timestamp_us, uint8* gray_img, int width, int height, int of_method);
    void process_detected_frames(double fps, double scaled_fps, const ComputeParams& params);
    void recalculate_gyro_data(double fps, bool final_pass);
    OpticalFlowPairWithTs get_of_lines_for_timestamp(int2& frame_size, int64 timestamp_us, int next_no, double scale, int num_frames, bool filter);
    OpticalFlowPairWithTs filter_of_lines(const OpticalFlowPairWithTs& lines, double scale);

}PoseEstimator;

typedef struct Detected {
    vector<float2> points;
    int frame;
    int64 timestamp_us;
    double avg_sharpness;
    bool is_forced;
}Detected;

typedef struct LensCalibrator {
    int rows;
    int columns;
    int width;
    int height;
    int max_images;
    int iterations;
    double max_sharpness;
    double rms;
    double2 objp;
    Matrix3 k;
    Vector4 d;
    double sum_sharpness;
    map<int, int> forced_frames; // HashSet<i32>
    bool no_marker;

    string digital_lens;
    vector<double> digital_lens_params;
    bool asymmetrical;

    map<int, Detected>all_matches;
    map<int, Detected>image_points;
    map<int, Detected>used_points;
}LensCalibrator;


typedef struct LensProfileDatabase {
    map<string, string> preset_map;
    map<string, LensProfile> db_map;
    // loaded_callbacks : Vec < Box < dyn FnOnce(&Self) + Send + Sync + 'static>>,
    bool loaded;
    int version;

    bool read_from_file(string url);

    bool contains_id(string id) {
        return db_map.find(id) != db_map.end();
    }
    LensProfile get_by_id(string id) {
        return db_map.find(id)->second;
    }
}LensProfileDatabase;


typedef struct InputFile {
    string url;
    string project_file_url;
    double image_sequence_fps;
    int image_sequence_start;
    string preset_name;
}InputFile;

typedef struct StabilizationParams {
    int2 size; // Full resolution input size
    int2 output_size; // Full resoution output size
    float4 background;

    double frame_readout_time;
    ReadoutDirection frame_readout_direction;

    float adaptive_zoom_window;
    double2 adaptive_zoom_center_offset;
    int adaptive_zoom_method;
    double3 additional_rotation;
    double3 additional_translation;
    float fov;
    bool fov_overview;
    float max_zoom;
    int max_zoom_iterations;
    bool show_safe_area;
    vector<double> fovs;
    vector<double> minimal_fovs;
    float min_fov;
    float fps;
    float fps_scale;
    float video_speed;
    bool video_speed_affects_smoothing;
    bool video_speed_affects_zooming;
    bool video_speed_affects_zooming_limit;
    map<int64, int64> speed_ramped_timestamps;
    int frame_count;
    double duration_ms;
    int64 video_created_at;
    vector<double2> trim_ranges;
    float video_rotation;

    float lens_correction_amount;
    float light_refraction_coefficient;
    BackgroundMode background_mode;
    double background_margin;
    double background_margin_feather;

    bool framebuffer_inverted;
    bool is_calibrator;

    bool stab_enabled;
    bool show_detected_features;
    bool show_optical_flow;

    int of_method;
    int current_device;
    map<int64, vector<double2>>zooming_debug_points;

    double get_trim_ratio() const {
        if (trim_ranges.size() < 1) { return 1.0; }
        double ret = 0.0;
        for (int i = 0; i < trim_ranges.size(); i++) {
            ret += trim_ranges[i].y - trim_ranges[i].x; // 作差再累加
        }
        return ret;
    }

    double get_scaled_duration_ms() const{
        return duration_ms / fps_scale; // fps_scale要给默认值1.0
    }

    double get_scaled_fps() const {
        return fps * fps_scale;
    }

    StabilizationParams() { // default values
        fov = 1.0;
        fov_overview = false;
        show_safe_area = false;
        min_fov = 1.0;

        stab_enabled = true;
        show_detected_features = true;
        show_optical_flow = true;
        frame_readout_time = 0.0;
        frame_readout_direction = ReadoutDirection::TopToBottom;
        adaptive_zoom_window = 4.0;
        adaptive_zoom_center_offset = double2(0.0, 0.0);
        adaptive_zoom_method = 1;

        additional_rotation = double3(0.0, 0.0, 0.0);
        additional_translation = double3(0.0, 0.0, 0.0);

        size = int2(0, 0);
        output_size = int2(0, 0);

        video_rotation = 0.0;

        max_zoom = 130.0f;
        max_zoom_iterations = 5;

        lens_correction_amount = 1.0;
        light_refraction_coefficient = 1.0;
        background_mode = BackgroundMode::SolidColor;
        background_margin = 0.0;
        background_margin_feather = 0.0;

        framebuffer_inverted = false;
        is_calibrator = false;


        background = float4(0.0, 0.0, 0.0, 0.0);

        of_method = 2;

        current_device = 0;

        fps = 0.0;
        fps_scale = 1.0;
        video_speed = 1.0;
        video_speed_affects_smoothing = true;
        video_speed_affects_zooming = true;
        video_speed_affects_zooming_limit = true;
        frame_count = 0;
        duration_ms = 0.0;
        video_created_at = 1.0;
    }

}StabilizationParams;


typedef struct StabilizationManager {
    GyroSource gyro;
    LensProfile lens;
    Smoothing smoothing;
    Stabilization stabilization;
    PoseEstimator pose_estimator;
    LensCalibrator lens_calibrator;
    uint64 current_compute_id;
    uint64 smoothing_checksum;
    uint64 zooming_checksum;
    bool prevent_recompute;
    bool smoothing_invalidated;
    bool zooming_invalidated;
    bool undistortion_invalidated;
    CameraIdentifier camera_id;
    LensProfileDatabase lens_profile_db;
    InputFile input_file;
    KeyframeManager keyframes;
    StabilizationParams params;

    ComputeParams get_compute_params(); // 构建计算参数

    // load lens profiler
    GyroflowCoreError load_lens_profile(string url);


    // init video info
    void init_from_video_data(double duration_ms, double fps, int frame_count, int2 video_size);

    GyroflowCoreError load_gyro_data(string url_, string url_csv, bool is_main_video, FileLoadOptions options);

    void override_video_fps(double fps, bool recompute);
 
    void invalidate_smoothing();
    void invalidate_zooming();

    // 增加导出数据的函数 => 在数据加载后导出 => 用于检查数据读取是否正确
    void export_gyro_data(string save_url);

    void recompute_undistortion();
    // 旋转平滑
    void recompute_smoothness();

    vector<int3> get_opticalflow_pixels(int64 timestamp_us, int num_frames, int2 size);
    void draw_overlays(DrawCanvas& drawing, int64 timestamp_us);

    StabilizationManager(); // 构造函数

}StabilizationManager;

 

typedef struct SyncParams {
    double initial_offset;
    bool initial_offset_inv;
    double search_size;
    bool calc_initial_fast;
    int max_sync_points;
    int every_nth_frame;
    double time_per_syncpoint;
    int of_method;
    int offset_method;
    int pose_method;
}SyncParams;


typedef struct AutosyncProcess {
    int frame_count;
    double scaled_fps;
    double org_fps;
    double fps_scale; // 默认值1.0
    string mode; // synchronize, guess_imu_orientation, estimate_rolling_shutter
    vector <pair<int64, int64>> ranges_us;
    vector <pair<int64, int64>> scaled_ranges_us;
    PoseEstimator estimator;
    int total_read_frames;
    int total_detected_frames;
    ComputeParams compute_params;
    SyncParams sync_params;

    vector<pair<int64, int64>> get_ranges();
    
    void feed_frame(int64 timestamp_us, int frame_no, int width, int height, int stride, uint8* pixels);

    void init_from_manager(StabilizationManager& sm, vector<double>& timestamps_fract, SyncParams sync_params, string mode);


}AutosyncProcess;

// ->impl Iterator<Item = (String, usize, Vec<u8>, Vec<u8>)> { // (frame, undistort, redistort)

typedef float2(Fn_cb)(float x, float y, const ComputeParams& compute_params, const FrameTransform& transform,double timestamp, int frame, double r_limit_sq, const vector<double>&mesh_data);

void parallel_exr(int width, int height, Fn_cb func, const ComputeParams& compute_params, const FrameTransform& transform, double timestamp, int frame, double r_limit_sq, const vector<double>& mesh_data);

void generate_stmaps(StabilizationManager& stab, bool per_frame);


typedef struct FovIterative {
    float2 input_dim;
    float2 output_dim;
    float output_inv_aspect;
    ComputeParams compute_params;
    map<int64, vector<float2>>debug_points;

    void new_from(const ComputeParams& compute_params, int2 org_output_size);

    vector<float2> points_around_rect(float w, float h, int w_div, int h_div);


}FovIterative;

typedef struct line_drawing {

    static vector<int2> Bresenham_line(float2 p1, float2 p2);

}line_drawing;


bool render_on_gpu_init(StabilizationManager& stabilizer, double timestamp, int frame, int width, int height, Buffers& buf);

void render_on_gpu_frame(StabilizationManager& stabilizer, double timestamp, int frame, Buffers& buf);

bool GL_render_init(int sizeForRS, int2 outputSize, int2 textureSize, string shaderPath, int kernelParmsSize, int2 canvasSize);

void GL_render_exec(uint8* input_frame, uint8_t* params, int paramsLen, uint8_t* matrices, int matricesLen, uint8_t* canvas, int canvasLen, float* meshData, int meshDataLen);


#endif
