#include "LauncherWindow.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QFormLayout>
#include <QCoreApplication>
#include <QDir>
#include <QFile>

LauncherWindow::LauncherWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("Hard Deck - Mission Launcher");
    resize(560, 420);

    auto* central = new QWidget(this);
    auto* mainLayout = new QVBoxLayout(central);

    auto* envGroup = new QGroupBox("Initial 6-DOF Flight Envelope & 1976 Standard Atmosphere", central);
    auto* form = new QFormLayout(envGroup);

    m_altitudeSpin = new QDoubleSpinBox(envGroup);
    m_altitudeSpin->setRange(0.0, 18000.0);
    m_altitudeSpin->setValue(3500.0);
    m_altitudeSpin->setSuffix(" m MSL");
    form->addRow("Initial Geopotential Altitude:", m_altitudeSpin);

    m_airspeedSpin = new QDoubleSpinBox(envGroup);
    m_airspeedSpin->setRange(60.0, 650.0);
    m_airspeedSpin->setValue(185.0);
    m_airspeedSpin->setSuffix(" m/s TAS");
    form->addRow("Initial True Airspeed:", m_airspeedSpin);

    auto* fuelRow = new QWidget(envGroup);
    auto* fuelLayout = new QHBoxLayout(fuelRow);
    fuelLayout->setContentsMargins(0, 0, 0, 0);
    m_fuelSlider = new QSlider(Qt::Horizontal, fuelRow);
    m_fuelSlider->setRange(200, 3200);
    m_fuelSlider->setValue(2450);
    m_fuelValueLabel = new QLabel("2450 kg", fuelRow);
    connect(m_fuelSlider, &QSlider::valueChanged, this, [this](int val) {
        m_fuelValueLabel->setText(QString("%1 kg").arg(val));
    });
    fuelLayout->addWidget(m_fuelSlider);
    fuelLayout->addWidget(m_fuelValueLabel);
    form->addRow("Internal Fuel Cell Load:", fuelRow);

    m_kollsmanCombo = new QComboBox(envGroup);
    m_kollsmanCombo->addItem("1013.25 hPa (29.92 inHg Standard)", 101325.0);
    m_kollsmanCombo->addItem("1008.00 hPa (Low Pressure Trough)", 100800.0);
    m_kollsmanCombo->addItem("1022.50 hPa (High Pressure Ridge)", 102250.0);
    form->addRow("Altimeter Kollsman Subscale:", m_kollsmanCombo);

    mainLayout->addWidget(envGroup);

    auto* sysGroup = new QGroupBox("Cockpit Electrical Bus & Pneumatic Configuration", central);
    auto* sysLayout = new QVBoxLayout(sysGroup);
    m_pitotHeatCheck = new QCheckBox("Pitot Tube Heating Element Breaker Closed (28V DC 18.5A)", sysGroup);
    m_pitotHeatCheck->setChecked(true);
    m_coldAndDarkCheck = new QCheckBox("Start Cold & Dark on Battery Bus (24V Lead-Acid Only, Gyros Uncaged)", sysGroup);
    m_coldAndDarkCheck->setChecked(false);
    sysLayout->addWidget(m_pitotHeatCheck);
    sysLayout->addWidget(m_coldAndDarkCheck);
    mainLayout->addWidget(sysGroup);

    m_launchButton = new QPushButton("Launch 240 Hz Native OpenGL 4.5 Simulator (Zero-HUD)", central);
    m_launchButton->setMinimumHeight(44);
    connect(m_launchButton, &QPushButton::clicked, this, &LauncherWindow::onLaunchSimulator);
    mainLayout->addWidget(m_launchButton);

    setCentralWidget(central);
    m_simProcess = new QProcess(this);
}

void LauncherWindow::onLaunchSimulator() {
    QString binaryPath = QDir::cleanPath(QCoreApplication::applicationDirPath() + "/../harddeck");
    if (!QFile::exists(binaryPath)) {
        binaryPath = QDir::cleanPath(QCoreApplication::applicationDirPath() + "/harddeck");
    }
    QStringList args;
    args << QString("--alt=%1").arg(m_altitudeSpin->value())
         << QString("--tas=%1").arg(m_airspeedSpin->value())
         << QString("--fuel=%1").arg(m_fuelSlider->value())
         << QString("--qnh=%1").arg(m_kollsmanCombo->currentData().toDouble())
         << QString("--pitot-heat=%1").arg(m_pitotHeatCheck->isChecked() ? 1 : 0)
         << QString("--cold-dark=%1").arg(m_coldAndDarkCheck->isChecked() ? 1 : 0);

    m_simProcess->start(binaryPath, args);
}

