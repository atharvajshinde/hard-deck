#pragma once
#include <QMainWindow>
#include <QDoubleSpinBox>
#include <QSlider>
#include <QCheckBox>
#include <QComboBox>
#include <QPushButton>
#include <QProcess>
#include <QLabel>

class LauncherWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit LauncherWindow(QWidget* parent = nullptr);

private slots:
    void onLaunchSimulator();

private:
    QDoubleSpinBox* m_altitudeSpin{nullptr};
    QDoubleSpinBox* m_airspeedSpin{nullptr};
    QSlider* m_fuelSlider{nullptr};
    QLabel* m_fuelValueLabel{nullptr};
    QComboBox* m_kollsmanCombo{nullptr};
    QCheckBox* m_pitotHeatCheck{nullptr};
    QCheckBox* m_coldAndDarkCheck{nullptr};
    QPushButton* m_launchButton{nullptr};
    QProcess* m_simProcess{nullptr};
};

