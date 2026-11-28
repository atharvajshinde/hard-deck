#include "Paths.hpp"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QStandardPaths>

namespace Paths {

QString configDir() {
    return QStandardPaths::writableLocation(QStandardPaths::GenericConfigLocation) + "/harddeck";
}

QString settingsFile() { return configDir() + "/settings.json"; }

QString dataDir() {
    return QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation) + "/harddeck";
}

QString resultsDir() { return dataDir() + "/results"; }

QString missionsDir(const QString& override) {
    const QString exe = QCoreApplication::applicationDirPath();
    QStringList candidates;
    if (!override.isEmpty()) candidates << override;
    candidates << exe + "/../../../data/missions"  // build/<preset>/launcher
               << exe + "/../../data/missions"
               << exe + "/../data/missions"
               << exe + "/../share/harddeck/data/missions"
               << exe + "/../share/harddeck/missions"
               << dataDir() + "/missions";
    for (const QString& c : candidates) {
        if (QDir(c).exists()) return QDir(c).absolutePath();
    }
    return {};
}

QString simBinary() {
    const QString exe = QCoreApplication::applicationDirPath();
    for (const QString& c : {exe + "/../harddeck", exe + "/harddeck"}) {
        if (QFile::exists(c)) return QDir::cleanPath(c);
    }
    return "harddeck";  // fall back to $PATH
}

}  // namespace Paths
