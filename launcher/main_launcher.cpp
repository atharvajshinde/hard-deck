#include "LauncherWindow.hpp"
#include <QApplication>
#include <QCommandLineParser>
#include <QTimer>

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    QApplication::setApplicationName("harddeck-launcher");

    QCommandLineParser parser;
    parser.setApplicationDescription("Hard Deck launcher");
    parser.addHelpOption();
    const QCommandLineOption missionsDir("missions-dir", "Directory containing mission JSON files.", "path");
    parser.addOption(missionsDir);
    const QCommandLineOption screenshot("screenshot",
        "Save each tab to <path>-<n>.png, write settings and quit (headless checks).", "path");
    parser.addOption(screenshot);
    parser.process(app);

    LauncherWindow window{parser.value(missionsDir)};
    window.show();
    if (parser.isSet(screenshot)) {
        QTimer::singleShot(200, &window, [&] {
            window.saveScreenshots(parser.value(screenshot));
            window.close();
        });
    }
    return app.exec();
}
