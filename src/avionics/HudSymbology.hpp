#pragma once
#include "core/MathTypes.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

/**
 * F-16-style HUD symbol generator. Pure math, no GL: it turns aircraft state into a list of
 * line segments and text strings in HUD coordinates, which render/HudRenderer draws collimated
 * on the combiner.
 *
 * HUD coordinates are the gnomonic (tangent-plane) projection of a body-frame direction
 * d = (x fwd, y right, z down) onto the plane one unit ahead of the boresight (body +x):
 *     u = y / x   (right),   v = -z / x   (up).
 * Great circles project to straight lines, so pitch-ladder rungs stay straight under any roll.
 * Angles are small enough that 0.01 HUD units ~ 10 mrad ~ 0.57 deg.
 */
namespace Avionics {

struct HudPoint {
    float u{0.0f};
    float v{0.0f};
};

struct HudLine {
    HudPoint a{};
    HudPoint b{};
};

enum class HudAlign : uint8_t { Left, Center, Right };

struct HudText {
    HudPoint pos{};          // anchor: vertical centre of the text line
    float height{0.008f};    // glyph height in HUD units
    HudAlign align{HudAlign::Left};
    std::array<char, 16> str{};
};

struct HudInputs {
    Core::Math::SimulationState state{};
    double qnhPa{101325.0};          // altimeter setting
    int roundsRemaining{0};
    bool sasOn{true};
    bool autoLevel{false};
    bool targetValid{false};         // draw target designator box + range
    Core::Math::Vec3 targetNED{};    // target position (m, NED)
    Core::Math::Vec3 targetVelNED{}; // target velocity (m/s, NED), for the gun lead solution
    double funnelWingspanM{10.7};    // EEGS wingspan setting (35 ft, F-16 default)
};

// Values the symbology derived; exported so tests and other displays can use them.
struct HudReadouts {
    double casKt{0.0};
    double mach{0.0};
    double baroAltFt{0.0};
    double headingDeg{0.0};         // true heading of the nose, [0, 360)
    double gLoad{1.0};
    double aoaDeg{0.0};
    double vviFpm{0.0};
    HudPoint fpm{};                 // flight-path marker position (unclamped)
    bool fpmValid{false};
    double targetRangeM{0.0};
};

inline constexpr std::size_t HUD_MAX_LINES = 768;
inline constexpr std::size_t HUD_MAX_TEXTS = 96;
inline constexpr std::size_t HUD_FUNNEL_POINTS = 16;

struct HudFunnelPoint {
    HudPoint centre{};      // where a round fired now appears at its time of flight
    double tofS{0.0};
    double rangeM{0.0};
    float halfWidth{0.0f};  // half the wingspan subtended at that range (HUD units)
};

struct HudFrame {
    std::array<HudLine, HUD_MAX_LINES> lines{};
    std::size_t lineCount{0};
    std::array<HudText, HUD_MAX_TEXTS> texts{};
    std::size_t textCount{0};
    std::array<HudFunnelPoint, HUD_FUNNEL_POINTS> funnel{};
    std::size_t funnelCount{0};
    HudReadouts readouts{};
    bool leadValid{false};  // gun lead reticle (solution from time of flight + gravity drop)
    HudPoint leadPoint{};
    double leadTofS{0.0};

    void clear() noexcept { lineCount = 0; textCount = 0; funnelCount = 0; readouts = {}; leadValid = false; leadPoint = {}; leadTofS = 0.0; }
};

// Field-of-view limits of the symbol area (HUD units), matched to the combiner glass in
// render/CockpitMeshRenderer: roughly +/-11 deg horizontally, +7 to -14 deg vertically.
struct HudLayout {
    static constexpr float LEFT = -0.20f;
    static constexpr float RIGHT = 0.20f;
    static constexpr float TOP = 0.12f;
    static constexpr float BOTTOM = -0.25f;
    static constexpr float SCALE_CENTRE_V = -0.055f; // CAS / altitude boxes
    static constexpr float HEADING_V = -0.215f;      // heading tape
};

class HudSymbology {
public:
    // Projects a body-frame direction. Returns false when it is behind the pilot.
    [[nodiscard]] static bool project(const Core::Math::Vec3& body, HudPoint& out) noexcept;

    // Calibrated airspeed (m/s) from static pressure and Mach (CADC, no pitot lag).
    [[nodiscard]] static double calibratedAirspeed(double staticPa, double mach) noexcept;
    // Barometric altitude (m) for a given altimeter setting (ISA troposphere).
    [[nodiscard]] static double baroAltitude(double staticPa, double qnhPa) noexcept;

    // EEGS gun-funnel prediction: rounds fired now, flown out with the gun's drag law, expressed
    // in the body frame the aircraft will have at each time of flight if it keeps its current
    // body rates and specific force. A target that holds the same turn sits on that point now.
    static std::size_t predictFunnel(const Core::Math::SimulationState& s, double wingspanM,
                                     std::array<HudFunnelPoint, HUD_FUNNEL_POINTS>& out) noexcept;

    void build(const HudInputs& in, HudFrame& out) const noexcept;
};

} // namespace Avionics
