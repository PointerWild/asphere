#include "project_a.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace project_a {

AspherePoint evaluateAsphere(const Config& cfg, double r) {
    if (!std::isfinite(r) || r < 0.0) throw std::runtime_error("radius must be finite and non-negative");
    const double c = 1.0 / cfg.R0;
    const double alpha = (1.0 + cfg.K) * c * c;
    const double q = 1.0 - alpha * r * r;
    if (!(q > 64.0 * std::numeric_limits<double>::epsilon()) || !std::isfinite(q)) throw std::runtime_error("asphere evaluation at/outside conic singular boundary; finite derivatives require a numerically separated q > 0");

    const double sqrt_q = std::sqrt(q);
    const double denom = 1.0 + sqrt_q;
    double sag = c * r * r / denom;
    double d1 = c * r / sqrt_q;
    double d2 = c / (q * sqrt_q);
    double d3 = 3.0 * c * alpha * r / (q * q * sqrt_q);

    for (std::size_t i = 0; i < cfg.A.size(); ++i) {
        const int n = static_cast<int>(2 * (i + 1));
        const double a = cfg.A[i];
        if (a == 0.0) continue;
        const double rn = std::pow(r, n);
        sag += a * rn;
        d1 += static_cast<double>(n) * a * std::pow(r, n - 1);
        d2 += static_cast<double>(n * (n - 1)) * a * std::pow(r, n - 2);
        if (n >= 3) d3 += static_cast<double>(n * (n - 1) * (n - 2)) * a * std::pow(r, n - 3);
    }

    if(!std::isfinite(sag)||!std::isfinite(d1)||!std::isfinite(d2)||!std::isfinite(d3)) throw std::runtime_error("nonfinite asphere output");
    const double normal_norm = std::sqrt(1.0 + d1 * d1);
    if(!std::isfinite(normal_norm)) throw std::runtime_error("nonfinite normal norm");
    AspherePoint out;
    out.q = q;
    out.sag = sag;
    out.d1 = d1;
    out.d2 = d2;
    out.d3 = d3;
    out.normal_r = -d1 / normal_norm;
    out.normal_z = 1.0 / normal_norm;
    out.normal_angle_deg = std::atan2(-d1, 1.0) * 180.0 / kPi;
    return out;
}

AspherePoint evaluateSignedMeridian(const Config& cfg, double x) {
    auto p = evaluateAsphere(cfg, std::abs(x));
    if (x < 0.0) { p.d1 = -p.d1; p.d3 = -p.d3; p.normal_r = -p.normal_r; p.normal_angle_deg = -p.normal_angle_deg; }
    return p;
}

double mathematicalDomainRadius(const Config& cfg) {
    const double one_plus_k = 1.0 + cfg.K;
    if (!(one_plus_k > 0.0)) return INFINITY;
    return cfg.R0 / std::sqrt(one_plus_k);
}

} // namespace project_a
