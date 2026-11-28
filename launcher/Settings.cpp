#include "Settings.hpp"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>

Settings Settings::load(const QString& path) {
    Settings s;
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return s;
    const QJsonObject root = QJsonDocument::fromJson(f.readAll()).object();

    s.lastMission = root["last_mission"].toString();

    const QJsonObject r = root["realism"].toObject();
    s.gloc = r["gloc"].toBool(s.gloc);
    s.aiSkill = r["ai_skill"].toString(s.aiSkill);
    s.infiniteFuel = r["infinite_fuel"].toBool(s.infiniteFuel);
    s.invulnerable = r["invulnerable"].toBool(s.invulnerable);

    const QJsonObject g = root["graphics"].toObject();
    s.width = g["width"].toInt(s.width);
    s.height = g["height"].toInt(s.height);
    s.fullscreen = g["fullscreen"].toBool(s.fullscreen);
    s.vsync = g["vsync"].toBool(s.vsync);
    s.msaa = g["msaa"].toInt(s.msaa);

    const QJsonObject ff = root["free_flight"].toObject();
    s.altM = ff["alt_m"].toDouble(s.altM);
    s.tasMps = ff["tas_mps"].toDouble(s.tasMps);
    s.fuelKg = ff["fuel_kg"].toDouble(s.fuelKg);
    s.qnhPa = ff["qnh_pa"].toDouble(s.qnhPa);
    s.pitotHeat = ff["pitot_heat"].toBool(s.pitotHeat);
    s.coldDark = ff["cold_dark"].toBool(s.coldDark);
    return s;
}

bool Settings::save(const QString& path, QString* error) const {
    QJsonObject root{
        {"schema_version", 1},
        {"last_mission", lastMission},
        {"realism", QJsonObject{{"gloc", gloc}, {"ai_skill", aiSkill},
                                {"infinite_fuel", infiniteFuel}, {"invulnerable", invulnerable}}},
        {"graphics", QJsonObject{{"width", width}, {"height", height}, {"fullscreen", fullscreen},
                                 {"vsync", vsync}, {"msaa", msaa}}},
        {"free_flight", QJsonObject{{"alt_m", altM}, {"tas_mps", tasMps}, {"fuel_kg", fuelKg},
                                    {"qnh_pa", qnhPa}, {"pitot_heat", pitotHeat}, {"cold_dark", coldDark}}},
    };
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly)) {
        if (error) *error = f.errorString();
        return false;
    }
    f.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    if (!f.commit()) {
        if (error) *error = f.errorString();
        return false;
    }
    return true;
}
