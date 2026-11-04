#pragma once

#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

// Building blocks of the closed-form inverse models (Paden-Kahan subproblems). The axes are unit vectors.
// Each robot arranges them according to its geometry.
namespace assist::robot::ik {

inline Vec3d flat(const Vec3d & w, const Vec3d & a) { return a - w * w.dot(a); }   // a without its part along w
inline Quat rotation(const Vec3d & w, double t) { return Quat::createFromRotationVector(w[0] * t, w[1] * t, w[2] * t); }

// rotation about w from a to b
inline double angle(const Vec3d & w, const Vec3d & a, const Vec3d & b) {
    const Vec3d x = flat(w, a), y = flat(w, b);
    return std::atan2(w.dot(cross(x, y)), x.dot(y));
}

// exp(a t_a) exp(b t_b) u = v, for 2 axes crossing at the origin: 0 or 2 solutions {t_a, t_b}
inline std::vector<std::pair<double, double>> crossingAxes(const Vec3d & a, const Vec3d & b, const Vec3d & u, const Vec3d & v) {
    const double ab = a.dot(b), den = ab * ab - 1;
    const double alpha = (ab * b.dot(u) - a.dot(v)) / den;
    const double beta = (ab * a.dot(v) - b.dot(u)) / den;
    const Vec3d n = cross(a, b);
    const double g2 = (u.dot(u) - alpha * alpha - beta * beta - 2 * alpha * beta * ab) / n.dot(n);
    if (g2 < -1e-6 * std::max(1.0, u.dot(u))) return {};
    const double g = std::sqrt(std::max(g2, 0.0));
    std::vector<std::pair<double, double>> out;
    for (const double sign : {1.0, -1.0}) {
        const Vec3d z = a * alpha + b * beta + n * (sign * g);
        out.push_back({angle(a, z, v), angle(b, u, z)});
    }
    return out;
}

// rotation of the point p about the axis (w, r) that puts it at the given distance from s: 0 or 2 solutions
inline std::vector<double> atDistance(const Vec3d & w, const Vec3d & r, const Vec3d & p, const Vec3d & s, double distance) {
    const Vec3d u = flat(w, p - r), v = flat(w, s - r);
    const double height = w.dot(p - s);
    const double c = (u.dot(u) + v.dot(v) - distance * distance + height * height) / (2 * std::sqrt(u.dot(u) * v.dot(v)));
    if (std::abs(c) > 1 + 1e-9) return {};
    const double spread = std::acos(std::clamp(c, -1.0, 1.0));
    const double middle = angle(w, u, v);
    return {middle + spread, middle - spread};
}

} // namespace assist::robot::ik
