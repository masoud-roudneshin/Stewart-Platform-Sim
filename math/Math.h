#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

using real_t = double;

constexpr real_t PI = 3.14159265358979323846;

inline std::array<real_t, 3> vec3_add(const std::array<real_t, 3>& a, 
                                      const std::array<real_t, 3>& b) noexcept
{

    return { a[0] + b[0] , a[1] + b[1] , a[2] + b[2] };

}

inline std::array<real_t, 3> vec3_sub(const std::array<real_t, 3>& a, 
                                      const std::array<real_t, 3>& b) noexcept
{

    return { a[0] - b[0] , a[1] - b[1] , a[2] - b[2] };

}

// Cross product of 2 vectors in R^3

inline std::array<real_t, 3> vec3_cross(const std::array<real_t, 3>& v1,
                                        const std::array<real_t, 3>& v2) noexcept
{
    std::array<real_t, 3> cross_vector_out;
    cross_vector_out[0] = v1[1] * v2[2] - v1[2] * v2[1];
    cross_vector_out[1] = v1[2] * v2[0] - v1[0] * v2[2];
    cross_vector_out[2] = v1[0] * v2[1] - v1[1] * v2[0];

    return { v1[1] * v2[2] - v1[2] * v2[1],
             v1[2] * v2[0] - v1[0] * v2[2],
             v1[0] * v2[1] - v1[1] * v2[0] };
};
// Euclidean norm of a 3D vector
inline real_t vec3_norm(const std::array<real_t, 3>& v) noexcept
{

    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// Multiply 3x3 matrix by 3D vector
inline std::array<real_t, 3> mat3_vec3_mul(const std::array<std::array<real_t, 3>, 3>& R,
                                           const std::array<real_t, 3>& v) noexcept
{

    return { R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
             R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
             R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2] };
}

// Rotation Matrix : R = R_z(yaw) * R_y(pitch) * R_x(roll)
inline void compute_rotation_matrix(real_t roll,
                                    real_t pitch,
                                    real_t yaw,
                                    std::array<std::array<real_t, 3>, 3>& R) noexcept
{

    const real_t cr = std::cos(roll), sr = std::sin(roll);
    const real_t cp = std::cos(pitch), sp = std::sin(pitch);
    const real_t cy = std::cos(yaw), sy = std::sin(yaw);


    R[0][0] = cy * cp;  
    R[0][1] = cy* sp* sr - sy * cr;
    R[0][2] = cy * sp * cr + sy * sr;

    R[1][0] = sy * cp;
    R[1][1] = sy * sp * sr + cy * cr;
    R[1][2] = sy * sp * cr - cy * sr;

    R[2][0] = -sp;
    R[2][1] = cp * sr;
    R[2][2] = cp * cr;
}

// ----------------- Clarke & Park Transformations -------------
// Clarke: 3-phase → 2-phase stationary frame
// Assumes ia + ib + ic = 0, so ic = -ia - ib
struct AlphaBeta { real_t alpha, beta; };
struct DQ { real_t d, q; };

inline AlphaBeta clarke_transform(real_t ia, real_t ib) noexcept
{
    return { ia , (ia + 2 * ib) / std::sqrt(3) };
}

inline DQ  park_transform(const AlphaBeta& ab, real_t theta_e) noexcept
{
    const real_t c = std::cos(theta_e), s = std::sin(theta_e);

    return {ab.alpha * c + ab.beta * s,
           -ab.alpha * s + ab.beta * c};
}
inline AlphaBeta inverse_park_transform(const DQ& dq, real_t theta_e) noexcept
{
    const real_t c = std::cos(theta_e), s = std::sin(theta_e);

    return { dq.d * c - dq.q * s, dq.d* s + dq.q * c };
}

