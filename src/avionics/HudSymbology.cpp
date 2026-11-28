#include "avionics/HudSymbology.hpp"
#include "weapons/GunBallistics.hpp"
#include "systems/AirData.hpp"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>

namespace Avionics {

namespace M = Core::Math;

namespace {

constexpr double MS_TO_KT = 1.0 / 0.514444;  // exact: 1 kt = 1852 m / 3600 s
constexpr double M_TO_FT = 1.0 / 0.3048;     // exact international foot
constexpr double FUNNEL_DT = 1.0 / 120.0;    // same step as the sim tick that flies the rounds

// Small builder around HudFrame that silently drops symbols once the fixed pools are full.
struct Builder {
    HudFrame& f;

    void line(float u0, float v0, float u1, float v1) noexcept {
        if (f.lineCount >= f.lines.size()) return;
        f.lines[f.lineCount++] = HudLine{{u0, v0}, {u1, v1}};
    }
    void line(HudPoint a, HudPoint b) noexcept { line(a.u, a.v, b.u, b.v); }

    void dashed(HudPoint a, HudPoint b, int dashes) noexcept {
        const int segs = dashes * 2 - 1;
        for (int i = 0; i < segs; i += 2) {
            const float t0 = static_cast<float>(i) / static_cast<float>(segs);
            const float t1 = static_cast<float>(i + 1) / static_cast<float>(segs);
            line(a.u + (b.u - a.u) * t0, a.v + (b.v - a.v) * t0,
                 a.u + (b.u - a.u) * t1, a.v + (b.v - a.v) * t1);
        }
    }

    void circle(HudPoint c, float r, int segs) noexcept {
        float pu = c.u + r, pv = c.v;
        for (int i = 1; i <= segs; ++i) {
            const double a = M::TWO_PI * static_cast<double>(i) / static_cast<double>(segs);
            const float nu = c.u + r * static_cast<float>(std::cos(a));
            const float nv = c.v + r * static_cast<float>(std::sin(a));
            line(pu, pv, nu, nv);
            pu = nu;
            pv = nv;
        }
    }

    void box(float u0, float v0, float u1, float v1) noexcept {
        line(u0, v0, u1, v0);
        line(u1, v0, u1, v1);
        line(u1, v1, u0, v1);
        line(u0, v1, u0, v0);
    }

    void text(float u, float v, float h, HudAlign align, const char* fmt, ...) noexcept
        __attribute__((format(printf, 6, 7))) {
        if (f.textCount >= f.texts.size()) return;
        HudText& t = f.texts[f.textCount++];
        t.pos = {u, v};
        t.height = h;
        t.align = align;
        va_list args;
        va_start(args, fmt);
        std::vsnprintf(t.str.data(), t.str.size(), fmt, args);
        va_end(args);
    }
};

[[nodiscard]] bool inField(HudPoint p, float margin) noexcept {
    return p.u > HudLayout::LEFT - margin && p.u < HudLayout::RIGHT + margin &&
           p.v > HudLayout::BOTTOM - margin && p.v < HudLayout::TOP + margin;
}

[[nodiscard]] double wrap360(double deg) noexcept {
    double d = std::fmod(deg, 360.0);
    if (d < 0.0) d += 360.0;
    return d;
}

// Rotation by angle |w| about w (right-handed), as a quaternion.
[[nodiscard]] M::Quat axisAngle(const M::Vec3& w) noexcept {
    const double ang = w.length();
    if (ang < 1e-12) return M::Quat{};
    const double s = std::sin(0.5 * ang) / ang;
    return M::Quat{std::cos(0.5 * ang), w.x * s, w.y * s, w.z * s};
}

void buildPitchLadder(Builder& b, const M::SimulationState& s, double trackRad, double gammaRad) {
    const double cpsi = std::cos(trackRad), spsi = std::sin(trackRad);
    const M::Vec3 rightW{-spsi, cpsi, 0.0};
    const M::Vec3 rightB = s.attitude.conjugateRotate(rightW);

    const int centreDeg = static_cast<int>(std::lround(gammaRad * M::RAD2DEG / 5.0)) * 5;
    for (int deg = centreDeg - 30; deg <= centreDeg + 30; deg += 5) {
        if (deg < -90 || deg > 90) continue;
        const double th = deg * M::DEG2RAD;
        const double cth = std::cos(th), sth = std::sin(th);
        const M::Vec3 centreW{cth * cpsi, cth * spsi, -sth};
        const M::Vec3 upW{-sth * cpsi, -sth * spsi, -cth}; // direction of increasing pitch
        const M::Vec3 cB = s.attitude.conjugateRotate(centreW);
        const M::Vec3 upB = s.attitude.conjugateRotate(upW);

        HudPoint c{};
        if (!HudSymbology::project(cB, c) || !inField(c, 0.15f)) continue;

        // A point `a` radians along the rung (great circle through the rung centre).
        auto at = [&](double a, double up, HudPoint& out) {
            return HudSymbology::project(cB + rightB * a + upB * up, out);
        };

        if (deg == 0) {
            // Horizon line, gapped around the centre.
            HudPoint p0{}, p1{}, p2{}, p3{};
            if (at(-0.30, 0.0, p0) && at(-0.035, 0.0, p1) && at(0.035, 0.0, p2) && at(0.30, 0.0, p3)) {
                b.line(p0, p1);
                b.line(p2, p3);
            }
            continue;
        }

        const double inner = 0.016, outer = 0.052, tick = deg > 0 ? -0.010 : 0.010;
        for (int side = -1; side <= 1; side += 2) {
            HudPoint pi{}, po{}, pt{}, pl{};
            if (!at(side * inner, 0.0, pi) || !at(side * outer, 0.0, po) ||
                !at(side * outer, tick, pt) || !at(side * (outer + 0.008), 0.0, pl)) {
                continue;
            }
            if (deg > 0) {
                b.line(pi, po);
            } else {
                b.dashed(pi, po, 3); // negative rungs are dashed
            }
            b.line(po, pt); // end tick points toward the horizon
            b.text(pl.u, pl.v, 0.0075f, side < 0 ? HudAlign::Right : HudAlign::Left, "%d", std::abs(deg));
        }
    }
}

void buildAirspeedScale(Builder& b, double casKt) {
    const float v0 = HudLayout::SCALE_CENTRE_V;
    constexpr float BASE = -0.130f, SPAN = 0.065f, PER_KT = 0.001f;
    const int lo = static_cast<int>(std::floor((casKt - SPAN / PER_KT) / 10.0)) * 10;
    const int hi = static_cast<int>(std::ceil((casKt + SPAN / PER_KT) / 10.0)) * 10;
    for (int kt = std::max(0, lo); kt <= hi; kt += 10) {
        const float v = v0 + static_cast<float>(kt - casKt) * PER_KT;
        if (std::abs(v - v0) > SPAN) continue;
        const bool major = kt % 50 == 0;
        b.line(BASE, v, BASE - (major ? 0.011f : 0.006f), v);
        if (major && std::abs(v - v0) > 0.013f) {
            b.text(BASE - 0.014f, v, 0.0070f, HudAlign::Right, "%d", kt);
        }
    }
    b.box(-0.180f, v0 - 0.0080f, -0.146f, v0 + 0.0080f);
    b.line(-0.146f, v0 + 0.0080f, -0.139f, v0);
    b.line(-0.146f, v0 - 0.0080f, -0.139f, v0);
    b.text(-0.149f, v0, 0.0090f, HudAlign::Right, "%d", static_cast<int>(std::lround(casKt)));
    b.text(-0.180f, v0 + 0.014f, 0.0065f, HudAlign::Left, "C");
}

void buildAltitudeScale(Builder& b, double altFt) {
    const float v0 = HudLayout::SCALE_CENTRE_V;
    constexpr float BASE = 0.130f, SPAN = 0.065f, PER_FT = 0.0001f;
    const int lo = static_cast<int>(std::floor((altFt - SPAN / PER_FT) / 100.0)) * 100;
    const int hi = static_cast<int>(std::ceil((altFt + SPAN / PER_FT) / 100.0)) * 100;
    for (int ft = lo; ft <= hi; ft += 100) {
        const float v = v0 + static_cast<float>(ft - altFt) * PER_FT;
        if (std::abs(v - v0) > SPAN) continue;
        const bool major = ft % 500 == 0;
        b.line(BASE, v, BASE + (major ? 0.011f : 0.006f), v);
        if (major && std::abs(v - v0) > 0.013f) {
            const int tenths = ft / 100; // thousands of feet with one decimal: 11.5 = 11,500 ft
            b.text(BASE + 0.014f, v, 0.0070f, HudAlign::Left, "%s%d.%d",
                   tenths < 0 ? "-" : "", std::abs(tenths) / 10, std::abs(tenths) % 10);
        }
    }
    b.box(0.146f, v0 - 0.0080f, 0.196f, v0 + 0.0080f);
    b.line(0.146f, v0 + 0.0080f, 0.139f, v0);
    b.line(0.146f, v0 - 0.0080f, 0.139f, v0);
    const int alt = static_cast<int>(std::lround(altFt / 10.0)) * 10; // HUD shows 10 ft steps
    if (std::abs(alt) >= 1000) {
        b.text(0.193f, v0, 0.0090f, HudAlign::Right, "%s%d,%03d", alt < 0 ? "-" : "",
               std::abs(alt) / 1000, std::abs(alt) % 1000);
    } else {
        b.text(0.193f, v0, 0.0090f, HudAlign::Right, "%d", alt);
    }
}

void buildHeadingTape(Builder& b, double hdgDeg) {
    constexpr float V = HudLayout::HEADING_V, SPAN = 0.060f, PER_DEG = 0.003f;
    const int lo = static_cast<int>(std::floor((hdgDeg - SPAN / PER_DEG) / 5.0)) * 5;
    const int hi = static_cast<int>(std::ceil((hdgDeg + SPAN / PER_DEG) / 5.0)) * 5;
    for (int d = lo; d <= hi; d += 5) {
        const float u = static_cast<float>(d - hdgDeg) * PER_DEG;
        if (std::abs(u) > SPAN) continue;
        const bool major = (d % 10) == 0;
        b.line(u, V, u, V + (major ? 0.007f : 0.004f));
        if (major) {
            const int label = static_cast<int>(wrap360(d)) / 10;
            b.text(u, V + 0.014f, 0.0070f, HudAlign::Center, "%02d", label);
        }
    }
    b.line(0.0f, V - 0.002f, -0.004f, V - 0.009f);
    b.line(0.0f, V - 0.002f, 0.004f, V - 0.009f);
}

void buildFlightPathMarker(Builder& b, HudPoint p) {
    constexpr float R = 0.0055f;
    b.circle(p, R, 16);
    b.line(p.u - R, p.v, p.u - 0.017f, p.v);
    b.line(p.u + R, p.v, p.u + 0.017f, p.v);
    b.line(p.u, p.v + R, p.u, p.v + 0.011f);
}

void buildFunnel(Builder& b, const HudFrame& f) {
    if (f.funnelCount < 3) return;
    HudPoint prevL{}, prevR{};
    for (std::size_t i = 0; i < f.funnelCount; ++i) {
        const std::size_t i0 = i == 0 ? 0 : i - 1;
        const std::size_t i1 = std::min(i + 1, f.funnelCount - 1);
        const float tu = f.funnel[i1].centre.u - f.funnel[i0].centre.u;
        const float tv = f.funnel[i1].centre.v - f.funnel[i0].centre.v;
        const float len = std::sqrt(tu * tu + tv * tv);
        float nu = 1.0f, nv = 0.0f;
        if (len > 1e-6f) { nu = -tv / len; nv = tu / len; }
        const HudPoint c = f.funnel[i].centre;
        const float hw = f.funnel[i].halfWidth;
        const HudPoint l{c.u + nu * hw, c.v + nv * hw};
        const HudPoint r{c.u - nu * hw, c.v - nv * hw};
        if (i > 0) {
            b.line(prevL, l);
            b.line(prevR, r);
        }
        prevL = l;
        prevR = r;
    }
}

} // namespace

bool HudSymbology::project(const M::Vec3& body, HudPoint& out) noexcept {
    if (body.x < 1e-3 * body.length()) return false;
    out.u = static_cast<float>(body.y / body.x);
    out.v = static_cast<float>(-body.z / body.x);
    return true;
}

double HudSymbology::calibratedAirspeed(double staticPa, double mach) noexcept {
    const double qc = Systems::AirData::pitotTotalPressure(staticPa, mach) - staticPa;
    return Systems::AirData::casFromImpactPressure(qc);
}

double HudSymbology::baroAltitude(double staticPa, double qnhPa) noexcept {
    // ISA troposphere: h = T0/L * (1 - (p/p_ref)^(R*L/g0)), T0/L = 44330.77 m, R*L/g0 = 0.190263.
    return 44330.77 * (1.0 - std::pow(std::max(1.0, staticPa) / std::max(1.0, qnhPa), 0.190263));
}

std::size_t HudSymbology::predictFunnel(const M::SimulationState& s, double wingspanM,
                                        std::array<HudFunnelPoint, HUD_FUNNEL_POINTS>& out) noexcept {
    using namespace Weapons::Gun;
    const M::Vec3 gravity{0.0, 0.0, G_ACCEL};
    const M::Vec3 ownVelW = s.attitude.rotate(s.body_velocity);
    const M::Vec3 ownAccW = s.attitude.rotate(s.accelerations) + gravity; // specific force + g
    M::Vec3 vel = s.attitude.rotate(
        s.body_velocity + M::Vec3{MUZZLE_VELOCITY_MS, 0.0, BORE_DEPRESSION * MUZZLE_VELOCITY_MS});
    M::Vec3 pos{};

    std::size_t n = 0;
    double t = 0.0;
    constexpr double FIRST_TOF = 0.10, TOF_STEP = 0.10;
    for (int step = 1; n < out.size() && step < 400; ++step) {
        // Same integrator and Mach-dependent drag as WeaponsSystem (Gun::step); pos is
        // relative to the muzzle, so add the ownship altitude for the density lookup.
        M::Vec3 abs = pos + s.ned_position;
        Weapons::Gun::step(abs, vel, FUNNEL_DT);
        pos = abs - s.ned_position;
        t = step * FUNNEL_DT;

        const double nextTof = FIRST_TOF + TOF_STEP * static_cast<double>(n);
        if (t + 1e-9 < nextTof) continue;

        const M::Vec3 own = ownVelW * t + ownAccW * (0.5 * t * t);
        const M::Vec3 relW = pos - own;
        // Body frame at time t: attitude(t) = attitude * exp(omega t). Undo the extra rotation.
        const M::Vec3 relNow = s.attitude.conjugateRotate(relW);
        const M::Quat undo = axisAngle(s.angular_velocity * -t);
        const M::Vec3 relFuture = undo.rotate(relNow);

        HudFunnelPoint p{};
        if (!project(relFuture, p.centre)) break;
        p.tofS = t;
        p.rangeM = relW.length();
        p.halfWidth = static_cast<float>(0.5 * wingspanM / std::max(1.0, p.rangeM));
        out[n++] = p;
    }
    return n;
}

void HudSymbology::build(const HudInputs& in, HudFrame& out) const noexcept {
    out.clear();
    Builder b{out};
    const M::SimulationState& s = in.state;

    HudReadouts& r = out.readouts;
    r.mach = s.mach;
    r.casKt = calibratedAirspeed(s.ambient_pressure, s.mach) * MS_TO_KT;
    r.baroAltFt = baroAltitude(s.ambient_pressure, in.qnhPa) * M_TO_FT;
    const M::Vec3 euler = s.attitude.toEulerAngles();
    r.headingDeg = wrap360(euler.z * M::RAD2DEG);
    r.gLoad = s.g_load;
    r.aoaDeg = s.alpha * M::RAD2DEG;
    const M::Vec3 velW = s.attitude.rotate(s.body_velocity);
    r.vviFpm = -velW.z * M_TO_FT * 60.0;
    r.fpmValid = project(s.body_velocity, r.fpm);

    const double horiz = std::hypot(velW.x, velW.y);
    const double track = horiz > 1.0 ? std::atan2(velW.y, velW.x) : euler.z;
    const double gamma = horiz > 1.0 || std::abs(velW.z) > 1.0 ? std::atan2(-velW.z, horiz) : euler.y;

    // Gun cross on the gun line.
    {
        const float gv = static_cast<float>(-Weapons::Gun::BORE_DEPRESSION);
        b.line(-0.010f, gv, -0.003f, gv);
        b.line(0.003f, gv, 0.010f, gv);
        b.line(0.0f, gv + 0.003f, 0.0f, gv + 0.010f);
        b.line(0.0f, gv - 0.003f, 0.0f, gv - 0.010f);
    }

    buildPitchLadder(b, s, track, gamma);

    if (r.fpmValid) {
        HudPoint p = r.fpm;
        p.u = std::clamp(p.u, HudLayout::LEFT + 0.03f, HudLayout::RIGHT - 0.03f);
        p.v = std::clamp(p.v, HudLayout::BOTTOM + 0.04f, HudLayout::TOP - 0.02f);
        buildFlightPathMarker(b, p);
    }

    buildAirspeedScale(b, r.casKt);
    buildAltitudeScale(b, r.baroAltFt);
    buildHeadingTape(b, r.headingDeg);

    // Data block: G top-left, Mach / AoA / gun status below the airspeed scale.
    const float v0 = HudLayout::SCALE_CENTRE_V;
    b.text(-0.180f, 0.090f, 0.0090f, HudAlign::Left, "%.1f", r.gLoad);
    b.text(-0.180f, v0 - 0.085f, 0.0075f, HudAlign::Left, "%.2f", r.mach);
    b.text(-0.180f, v0 - 0.100f, 0.0075f, HudAlign::Left, "AOA %.1f", r.aoaDeg);
    b.text(-0.180f, v0 - 0.130f, 0.0075f, HudAlign::Left, "GUN %d", in.roundsRemaining);
    b.text(0.150f, v0 - 0.085f, 0.0075f, HudAlign::Left, "%+.0f", r.vviFpm);
    if (in.autoLevel) {
        b.text(0.0f, 0.090f, 0.0075f, HudAlign::Center, "AUTO LVL");
    } else if (!in.sasOn) {
        b.text(0.0f, 0.090f, 0.0075f, HudAlign::Center, "FLCS RAW");
    }

    // EEGS funnel.
    out.funnelCount = predictFunnel(s, in.funnelWingspanM, out.funnel);
    buildFunnel(b, out);

    // Target designator box and range, plus the gun lead reticle (time of flight, drag, drop).
    if (in.targetValid) {
        const Weapons::Gun::LeadSolution lead =
            Weapons::Gun::solveLead(s, in.targetNED, in.targetVelNED);
        HudPoint lp{};
        out.leadValid = lead.valid && project(lead.aimBody, lp);
        if (out.leadValid) {
            out.leadPoint = lp;
            out.leadTofS = lead.tofS;
            if (inField(lp, 0.0f)) b.circle(lp, 0.007f, 16);
        }
        const M::Vec3 relW = in.targetNED - s.ned_position;
        r.targetRangeM = relW.length();
        HudPoint tp{};
        if (project(s.attitude.conjugateRotate(relW), tp) && inField(tp, 0.0f)) {
            b.box(tp.u - 0.010f, tp.v - 0.010f, tp.u + 0.010f, tp.v + 0.010f);
        }
        b.text(0.150f, v0 - 0.130f, 0.0075f, HudAlign::Left, "R %.0f",
               r.targetRangeM * M_TO_FT);
    }
}

} // namespace Avionics
