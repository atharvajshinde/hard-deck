#pragma once
#include <QString>
#include <QStringList>

// XDG locations shared by the launcher and the sim (see docs/schemas/README.md).
namespace Paths {
QString configDir();     // ~/.config/harddeck
QString settingsFile();  // ~/.config/harddeck/settings.json
QString dataDir();       // ~/.local/share/harddeck
QString resultsDir();    // ~/.local/share/harddeck/results
// First existing mission directory; `override` (from --missions-dir) wins if set.
QString missionsDir(const QString& override);
QString simBinary();
}  // namespace Paths
