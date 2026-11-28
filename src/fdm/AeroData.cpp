#include "fdm/AeroData.hpp"

#include <nlohmann/json.hpp>

#include <fstream>
#include <stdexcept>

namespace Fdm {
namespace {

using nlohmann::json;

// Exact unit conversions (NIST SP 811).
constexpr double FT = 0.3048;                 // m
constexpr double LBF = 4.4482216152605;       // N
constexpr double SLUG = LBF / FT;             // kg (= 14.5939...)
constexpr double SLUG_FT2 = SLUG * FT * FT;   // kg*m^2
constexpr double G0_FT = 32.174048556430446;  // ft/s^2 (9.80665 / 0.3048)

const json& req(const json& j, const char* key) {
    if (!j.contains(key)) throw std::runtime_error(std::string("aero.json: missing key '") + key + "'");
    return j.at(key);
}

std::vector<double> axis(const json& root, const std::string& name) {
    return req(req(root, "axes"), name.c_str()).get<std::vector<double>>();
}

Core::Table1D table1(const json& root, const char* name) {
    const json& t = req(req(root, "tables"), name);
    const auto axes = req(t, "axes").get<std::vector<std::string>>();
    if (axes.size() != 1) throw std::runtime_error(std::string("aero.json: ") + name + " must be 1-D");
    try {
        return Core::Table1D({axis(root, axes[0])}, req(t, "data").get<std::vector<double>>());
    } catch (const std::invalid_argument& e) {
        throw std::runtime_error(std::string("aero.json: ") + name + ": " + e.what());
    }
}

Core::Table2D table2(const json& root, const char* name) {
    const json& t = req(req(root, "tables"), name);
    const auto axes = req(t, "axes").get<std::vector<std::string>>();
    if (axes.size() != 2) throw std::runtime_error(std::string("aero.json: ") + name + " must be 2-D");
    auto a0 = axis(root, axes[0]);
    auto a1 = axis(root, axes[1]);
    const auto rows = req(t, "data").get<std::vector<std::vector<double>>>();
    if (rows.size() != a0.size())
        throw std::runtime_error(std::string("aero.json: ") + name + ": wrong row count");
    std::vector<double> flat;
    flat.reserve(a0.size() * a1.size());
    for (const auto& r : rows) {
        if (r.size() != a1.size())
            throw std::runtime_error(std::string("aero.json: ") + name + ": wrong column count");
        flat.insert(flat.end(), r.begin(), r.end());
    }
    try {
        return Core::Table2D({std::move(a0), std::move(a1)}, std::move(flat));
    } catch (const std::invalid_argument& e) {
        throw std::runtime_error(std::string("aero.json: ") + name + ": " + e.what());
    }
}

} // namespace

AeroData loadAeroData(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open aero data: " + path);
    json root;
    try {
        in >> root;
    } catch (const json::exception& e) {
        throw std::runtime_error("aero.json parse error: " + std::string(e.what()));
    }

    try {
        AeroData d;
        const json& g = req(root, "geometry");
        d.S_m2 = req(g, "S").get<double>() * FT * FT;
        d.b_m = req(g, "b").get<double>() * FT;
        d.cbar_m = req(g, "cbar").get<double>() * FT;
        d.xcg_ref = req(g, "xcg_ref").get<double>();

        const json& m = req(root, "mass");
        d.mass_kg = req(m, "weight").get<double>() / G0_FT * SLUG;
        d.Ixx = req(m, "Ixx").get<double>() * SLUG_FT2;
        d.Iyy = req(m, "Iyy").get<double>() * SLUG_FT2;
        d.Izz = req(m, "Izz").get<double>() * SLUG_FT2;
        d.Ixz = req(m, "Ixz").get<double>() * SLUG_FT2;
        d.engine_h = req(m, "engine_h").get<double>() * SLUG_FT2;

        const json& f = req(root, "formula");
        d.CY_beta = req(f, "CY_beta").get<double>();
        d.CY_ail = req(f, "CY_ail").get<double>();
        d.CY_rdr = req(f, "CY_rdr").get<double>();
        d.CZ_beta2_scale_deg = req(f, "CZ_beta2_scale_deg").get<double>();
        d.CZ_elev = req(f, "CZ_elev").get<double>();
        d.CZ_elev_norm_deg = req(f, "CZ_elev_norm_deg").get<double>();
        d.ail_norm_deg = req(f, "ail_norm_deg").get<double>();
        d.rdr_norm_deg = req(f, "rdr_norm_deg").get<double>();

        d.CX = table2(root, "CX");
        d.CM = table2(root, "CM");
        d.CZ = table1(root, "CZ");
        d.CL = table2(root, "CL");
        d.CN = table2(root, "CN");
        d.DLDA = table2(root, "DLDA");
        d.DLDR = table2(root, "DLDR");
        d.DNDA = table2(root, "DNDA");
        d.DNDR = table2(root, "DNDR");
        d.CXq = table1(root, "CXq");
        d.CYr = table1(root, "CYr");
        d.CYp = table1(root, "CYp");
        d.CZq = table1(root, "CZq");
        d.Clr = table1(root, "Clr");
        d.Clp = table1(root, "Clp");
        d.Cmq = table1(root, "Cmq");
        d.Cnr = table1(root, "Cnr");
        d.Cnp = table1(root, "Cnp");
        return d;
    } catch (const json::exception& e) {
        throw std::runtime_error("aero.json schema error: " + std::string(e.what()));
    }
}

} // namespace Fdm
