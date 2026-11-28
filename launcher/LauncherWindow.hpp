#pragma once
#include "Settings.hpp"
#include <QMainWindow>
#include <QProcess>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSlider;
class QSpinBox;
class QTabWidget;
class MissionBrowser;
class ResultsPage;

class LauncherWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit LauncherWindow(const QString& missionsDirOverride, QWidget* parent = nullptr);
    void saveScreenshots(const QString& prefix);

protected:
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onLaunchSimulator();

private:
    QWidget* buildSettingsPage();
    void applySettingsToUi();
    void readSettingsFromUi();
    bool saveSettings();

    Settings m_settings;
    QTabWidget* m_tabs{nullptr};
    MissionBrowser* m_missions{nullptr};
    ResultsPage* m_results{nullptr};

    // Realism
    QCheckBox* m_glocCheck{nullptr};
    QComboBox* m_aiSkillCombo{nullptr};
    QCheckBox* m_infiniteFuelCheck{nullptr};
    QCheckBox* m_invulnerableCheck{nullptr};
    // Graphics
    QComboBox* m_resolutionCombo{nullptr};
    QCheckBox* m_fullscreenCheck{nullptr};
    QCheckBox* m_vsyncCheck{nullptr};
    QComboBox* m_msaaCombo{nullptr};
    // Free flight
    QDoubleSpinBox* m_altitudeSpin{nullptr};
    QDoubleSpinBox* m_airspeedSpin{nullptr};
    QSlider* m_fuelSlider{nullptr};
    QLabel* m_fuelValueLabel{nullptr};
    QComboBox* m_kollsmanCombo{nullptr};
    QCheckBox* m_pitotHeatCheck{nullptr};
    QCheckBox* m_coldAndDarkCheck{nullptr};

    QLabel* m_statusLabel{nullptr};
    QPushButton* m_launchButton{nullptr};
    QProcess* m_simProcess{nullptr};
};
