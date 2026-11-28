#pragma once
#include <QString>

// Mirrors docs/schemas/settings.schema.json.
struct Settings {
    QString lastMission;

    bool gloc{true};
    QString aiSkill{"mission"};
    bool infiniteFuel{false};
    bool invulnerable{false};

    int width{1920};
    int height{1080};
    bool fullscreen{false};
    bool vsync{true};
    int msaa{4};

    double altM{3500.0};
    double tasMps{185.0};
    double fuelKg{2450.0};
    double qnhPa{101325.0};
    bool pitotHeat{true};
    bool coldDark{false};

    static Settings load(const QString& path);
    bool save(const QString& path, QString* error = nullptr) const;
};
