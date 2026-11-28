#pragma once
#include <cmath>
#include <cstdint>
#include <immintrin.h>
#include <algorithm>
#include <array>

namespace Core::Math {

constexpr double PI = 3.14159265358979323846;
constexpr double TWO_PI = 2.0 * PI;
constexpr double HALF_PI = 0.5 * PI;
constexpr double DEG2RAD = PI / 180.0;
constexpr double RAD2DEG = 180.0 / PI;
constexpr double G0 = 9.80665;

struct alignas(32) Vec3 {
    double x{0.0}, y{0.0}, z{0.0}, _pad{0.0};

    constexpr Vec3() = default;
    constexpr Vec3(double px, double py, double pz) : x(px), y(py), z(pz), _pad(0.0) {}

    constexpr Vec3 operator+(const Vec3& r) const noexcept { return {x + r.x, y + r.y, z + r.z}; }
    constexpr Vec3 operator-(const Vec3& r) const noexcept { return {x - r.x, y - r.y, z - r.z}; }
    constexpr Vec3 operator-() const noexcept { return {-x, -y, -z}; }
    constexpr Vec3 operator*(double s) const noexcept { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(double s) const noexcept {
        double inv = 1.0 / s;
        return {x * inv, y * inv, z * inv};
    }
    constexpr Vec3& operator+=(const Vec3& r) noexcept { x += r.x; y += r.y; z += r.z; return *this; }
    constexpr Vec3& operator-=(const Vec3& r) noexcept { x -= r.x; y -= r.y; z -= r.z; return *this; }
    constexpr Vec3& operator*=(double s) noexcept { x *= s; y *= s; z *= s; return *this; }

    [[nodiscard]] constexpr double dot(const Vec3& r) const noexcept {
        return x * r.x + y * r.y + z * r.z;
    }
    [[nodiscard]] constexpr Vec3 cross(const Vec3& r) const noexcept {
        return { y * r.z - z * r.y, z * r.x - x * r.z, x * r.y - y * r.x };
    }
    [[nodiscard]] constexpr double lengthSq() const noexcept { return dot(*this); }
    [[nodiscard]] double length() const noexcept { return std::sqrt(lengthSq()); }
    [[nodiscard]] Vec3 normalized() const noexcept {
        double len = length();
        return len > 1e-12 ? (*this / len) : Vec3{0.0, 0.0, 0.0};
    }

    [[nodiscard]] static constexpr Vec3 lerp(const Vec3& a, const Vec3& b, double t) noexcept {
        return a + (b - a) * t;
    }
};

struct alignas(32) Quat {
    double w{1.0}, x{0.0}, y{0.0}, z{0.0};

    constexpr Quat() = default;
    constexpr Quat(double pw, double px, double py, double pz) : w(pw), x(px), y(py), z(pz) {}

    [[nodiscard]] constexpr Quat operator*(const Quat& r) const noexcept {
        return {
            w * r.w - x * r.x - y * r.y - z * r.z,
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w
        };
    }

    [[nodiscard]] Vec3 rotate(const Vec3& v) const noexcept {
        Vec3 qv{x, y, z};
        Vec3 uv = qv.cross(v);
        Vec3 uuv = qv.cross(uv);
        return v + (uv * (2.0 * w)) + (uuv * 2.0);
    }

    [[nodiscard]] Vec3 conjugateRotate(const Vec3& v) const noexcept {
        Vec3 qv{-x, -y, -z};
        Vec3 uv = qv.cross(v);
        Vec3 uuv = qv.cross(uv);
        return v + (uv * (2.0 * w)) + (uuv * 2.0);
    }

    void normalize() noexcept {
        double magSq = w * w + x * x + y * y + z * z;
        if (magSq > 1e-14) {
            double inv = 1.0 / std::sqrt(magSq);
            w *= inv; x *= inv; y *= inv; z *= inv;
        } else {
            w = 1.0; x = y = z = 0.0;
        }
    }

    [[nodiscard]] Vec3 toEulerAngles() const noexcept {
        Vec3 euler;
        double sinr_cosp = 2.0 * (w * x + y * z);
        double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        euler.x = std::atan2(sinr_cosp, cosr_cosp);

        double sinp = 2.0 * (w * y - z * x);
        if (std::abs(sinp) >= 1.0)
            euler.y = std::copysign(HALF_PI, sinp);
        else
            euler.y = std::asin(sinp);

        double siny_cosp = 2.0 * (w * z + x * y);
        double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
        euler.z = std::atan2(siny_cosp, cosy_cosp);

        return euler;
    }

    [[nodiscard]] static Quat nlerp(const Quat& a, const Quat& b, double t) noexcept {
        double cosHalfTheta = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
        double sign = (cosHalfTheta < 0.0) ? -1.0 : 1.0;
        Quat res{
            (1.0 - t) * a.w + t * (b.w * sign),
            (1.0 - t) * a.x + t * (b.x * sign),
            (1.0 - t) * a.y + t * (b.y * sign),
            (1.0 - t) * a.z + t * (b.z * sign)
        };
        res.normalize();
        return res;
    }
};

struct alignas(64) Mat4f {
    std::array<float, 16> m{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };

    [[nodiscard]] static Mat4f identity() noexcept { return Mat4f{}; }

    [[nodiscard]] static Mat4f fromQuat(const Quat& q) noexcept {
        Mat4f out = identity();
        double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
        double xx = q.x * q.x, xy = q.x * q.y, xz = q.x * q.z;
        double yy = q.y * q.y, yz = q.y * q.z, zz = q.z * q.z;

        out.m[0]  = static_cast<float>(1.0 - 2.0 * (yy + zz));
        out.m[1]  = static_cast<float>(2.0 * (xy + wz));
        out.m[2]  = static_cast<float>(2.0 * (xz - wy));

        out.m[4]  = static_cast<float>(2.0 * (xy - wz));
        out.m[5]  = static_cast<float>(1.0 - 2.0 * (xx + zz));
        out.m[6]  = static_cast<float>(2.0 * (yz + wx));

        out.m[8]  = static_cast<float>(2.0 * (xz + wy));
        out.m[9]  = static_cast<float>(2.0 * (yz - wx));
        out.m[10] = static_cast<float>(1.0 - 2.0 * (xx + yy));
        return out;
    }

    [[nodiscard]] static Mat4f fromTranslationRotationScale(
        float tx, float ty, float tz,
        float angleRad, float ax, float ay, float az,
        float sx = 1.0f, float sy = 1.0f, float sz = 1.0f) noexcept
    {
        Mat4f res;
        float c = std::cos(angleRad);
        float s = std::sin(angleRad);
        float omc = 1.0f - c;

        res.m[0]  = (ax * ax * omc + c) * sx;
        res.m[1]  = (ay * ax * omc + az * s) * sx;
        res.m[2]  = (az * ax * omc - ay * s) * sx;
        res.m[3]  = 0.0f;

        res.m[4]  = (ax * ay * omc - az * s) * sy;
        res.m[5]  = (ay * ay * omc + c) * sy;
        res.m[6]  = (az * ay * omc + ax * s) * sy;
        res.m[7]  = 0.0f;

        res.m[8]  = (ax * az * omc + ay * s) * sz;
        res.m[9]  = (ay * az * omc - ax * s) * sz;
        res.m[10] = (az * az * omc + c) * sz;
        res.m[11] = 0.0f;

        res.m[12] = tx;
        res.m[13] = ty;
        res.m[14] = tz;
        res.m[15] = 1.0f;
        return res;
    }

    // Reverse-Z infinite perspective matrix (Zero-to-One clip space, Near->1.0, Far->0.0)
    [[nodiscard]] static Mat4f perspectiveReverseZ(float fovYRad, float aspect, float zNear) noexcept {
        Mat4f res{};
        float f = 1.0f / std::tan(fovYRad * 0.5f);
        res.m.fill(0.0f);
        res.m[0]  = f / aspect;
        res.m[5]  = f;
        res.m[10] = 0.0f;
        res.m[11] = -1.0f;
        res.m[14] = zNear;
        return res;
    }

    [[nodiscard]] static Mat4f lookAt(const Vec3& eye, const Vec3& target, const Vec3& up) noexcept {
        Vec3 f = (target - eye).normalized();
        Vec3 s = f.cross(up).normalized();
        Vec3 u = s.cross(f);

        Mat4f res = identity();
        res.m[0] = static_cast<float>(s.x);
        res.m[4] = static_cast<float>(s.y);
        res.m[8] = static_cast<float>(s.z);

        res.m[1] = static_cast<float>(u.x);
        res.m[5] = static_cast<float>(u.y);
        res.m[9] = static_cast<float>(u.z);

        res.m[2]  = static_cast<float>(-f.x);
        res.m[6]  = static_cast<float>(-f.y);
        res.m[10] = static_cast<float>(-f.z);

        res.m[12] = static_cast<float>(-s.dot(eye));
        res.m[13] = static_cast<float>(-u.dot(eye));
        res.m[14] = static_cast<float>(f.dot(eye));
        return res;
    }

    [[nodiscard]] Mat4f operator*(const Mat4f& r) const noexcept {
        Mat4f out{};
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row < 4; ++row) {
                out.m[col * 4 + row] =
                    m[0 * 4 + row] * r.m[col * 4 + 0] +
                    m[1 * 4 + row] * r.m[col * 4 + 1] +
                    m[2 * 4 + row] * r.m[col * 4 + 2] +
                    m[3 * 4 + row] * r.m[col * 4 + 3];
            }
        }
        return out;
    }
};

struct alignas(64) SimulationState {
    Vec3 body_velocity;     // u, v, w (m/s)
    Vec3 angular_velocity;  // p, q, r (rad/s)
    Quat attitude;          // Orientation relative to NED
    Vec3 ned_position;      // North, East, Down (m)
    Vec3 accelerations;     // Specific forces in body axes (m/s^2)
    double alpha{0.0};      // Angle of Attack (rad)
    double beta{0.0};       // Sideslip (rad)
    double tas{0.0};        // True Airspeed (m/s)
    double mach{0.0};
    double dynamic_pressure{0.0}; // Pa
    double ambient_pressure{101325.0}; // Pa
    double ambient_temperature{288.15}; // K
    double ambient_density{1.225}; // kg/m^3
    double dynamic_viscosity{1.7894e-5}; // kg/(m*s)
    double g_load{1.0};     // Normal load factor (-a_z / g0)
    double sim_time{0.0};   // Monotonic physics timestamp (s)
};

} // namespace Core::Math
