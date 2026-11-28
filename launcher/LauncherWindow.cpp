#include "LauncherWindow.hpp"
#include "MissionBrowser.hpp"
#include "Paths.hpp"
#include "ResultsPage.hpp"
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTabWidget>
#include <QVBoxLayout>
#include <cmath>

namespace {
void selectData(QComboBox* combo, const QVariant& value) {
    const int i = combo->findData(value);
    if (i >= 0) combo->setCurrentIndex(i);
}
}  // namespace

LauncherWindow::LauncherWindow(const QString& missionsDirOverride, QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("Hard Deck Launcher");
    resize(820, 600);

    auto* central = new QWidget(this);
    auto* mainLayout = new QVBoxLayout(central);

    m_tabs = new QTabWidget(central);
    m_missions = new MissionBrowser(m_tabs);
    m_results = new ResultsPage(Paths::resultsDir(), m_tabs);
    m_tabs->addTab(m_missions, "Missions");
    m_tabs->addTab(buildSettingsPage(), "Settings");
    m_tabs->addTab(m_results, "Results");
    mainLayout->addWidget(m_tabs);

    auto* bottom = new QHBoxLayout();
    m_statusLabel = new QLabel(central);
    m_launchButton = new QPushButton("Launch", central);
    m_launchButton->setMinimumHeight(40);
    m_launchButton->setMinimumWidth(160);
    bottom->addWidget(m_statusLabel, 1);
    bottom->addWidget(m_launchButton);
    mainLayout->addLayout(bottom);
    setCentralWidget(central);

    m_settings = Settings::load(Paths::settingsFile());
    applySettingsToUi();
    m_missions->scan(Paths::missionsDir(missionsDirOverride));
    m_missions->selectById(m_settings.lastMission);

    m_simProcess = new QProcess(this);
    m_simProcess->setProcessChannelMode(QProcess::ForwardedChannels);
    connect(m_launchButton, &QPushButton::clicked, this, &LauncherWindow::onLaunchSimulator);
    connect(m_simProcess, &QProcess::started, this, [this] {
        m_launchButton->setEnabled(false);
        m_statusLabel->setText("Simulator running…");
    });
    connect(m_simProcess, &QProcess::finished, this, [this](int code, QProcess::ExitStatus status) {
        m_launchButton->setEnabled(true);
        m_statusLabel->setText(status == QProcess::NormalExit ? QString("Simulator exited (code %1).").arg(code)
                                                              : QString("Simulator crashed."));
        m_results->refresh();
    });
    connect(m_simProcess, &QProcess::errorOccurred, this, [this](QProcess::ProcessError err) {
        if (err == QProcess::FailedToStart) {
            m_launchButton->setEnabled(true);
            m_statusLabel->setText("Failed to start simulator: " + m_simProcess->errorString());
        }
    });
}

QWidget* LauncherWindow::buildSettingsPage() {
    auto* page = new QWidget(m_tabs);
    auto* layout = new QVBoxLayout(page);

    auto* realism = new QGroupBox("Difficulty and realism", page);
    auto* rForm = new QFormLayout(realism);
    m_glocCheck = new QCheckBox("G-induced loss of consciousness", realism);
    m_aiSkillCombo = new QComboBox(realism);
    m_aiSkillCombo->addItem("As set by mission", "mission");
    for (const char* s : {"rookie", "regular", "veteran", "ace"}) {
        QString label = s;
        label[0] = label[0].toUpper();
        m_aiSkillCombo->addItem(label, s);
    }
    m_infiniteFuelCheck = new QCheckBox("Infinite fuel", realism);
    m_invulnerableCheck = new QCheckBox("Invulnerable", realism);
    rForm->addRow(m_glocCheck);
    rForm->addRow("AI skill:", m_aiSkillCombo);
    rForm->addRow(m_infiniteFuelCheck);
    rForm->addRow(m_invulnerableCheck);
    layout->addWidget(realism);

    auto* graphics = new QGroupBox("Graphics", page);
    auto* gForm = new QFormLayout(graphics);
    m_resolutionCombo = new QComboBox(graphics);
    for (const QSize& sz : {QSize(1280, 720), QSize(1600, 900), QSize(1920, 1080), QSize(2560, 1440), QSize(3840, 2160)})
        m_resolutionCombo->addItem(QString("%1 × %2").arg(sz.width()).arg(sz.height()), sz);
    m_fullscreenCheck = new QCheckBox("Fullscreen", graphics);
    m_vsyncCheck = new QCheckBox("V-sync", graphics);
    m_msaaCombo = new QComboBox(graphics);
    for (int s : {0, 2, 4, 8}) m_msaaCombo->addItem(s == 0 ? QString("Off") : QString("%1×").arg(s), s);
    gForm->addRow("Resolution:", m_resolutionCombo);
    gForm->addRow(m_fullscreenCheck);
    gForm->addRow(m_vsyncCheck);
    gForm->addRow("MSAA:", m_msaaCombo);
    layout->addWidget(graphics);

    auto* ff = new QGroupBox("Free flight (when no mission is selected)", page);
    auto* fForm = new QFormLayout(ff);
    m_altitudeSpin = new QDoubleSpinBox(ff);
    m_altitudeSpin->setRange(0.0, 18000.0);
    m_altitudeSpin->setSuffix(" m MSL");
    m_airspeedSpin = new QDoubleSpinBox(ff);
    m_airspeedSpin->setRange(60.0, 650.0);
    m_airspeedSpin->setSuffix(" m/s TAS");
    auto* fuelRow = new QWidget(ff);
    auto* fuelLayout = new QHBoxLayout(fuelRow);
    fuelLayout->setContentsMargins(0, 0, 0, 0);
    m_fuelSlider = new QSlider(Qt::Horizontal, fuelRow);
    m_fuelSlider->setRange(200, 3200);
    m_fuelValueLabel = new QLabel(fuelRow);
    connect(m_fuelSlider, &QSlider::valueChanged, this,
            [this](int val) { m_fuelValueLabel->setText(QString("%1 kg").arg(val)); });
    fuelLayout->addWidget(m_fuelSlider);
    fuelLayout->addWidget(m_fuelValueLabel);
    m_kollsmanCombo = new QComboBox(ff);
    m_kollsmanCombo->addItem("1013.25 hPa (29.92 inHg standard)", 101325.0);
    m_kollsmanCombo->addItem("1008.00 hPa (low)", 100800.0);
    m_kollsmanCombo->addItem("1022.50 hPa (high)", 102250.0);
    m_pitotHeatCheck = new QCheckBox("Pitot heat on", ff);
    m_coldAndDarkCheck = new QCheckBox("Start cold and dark", ff);
    fForm->addRow("Altitude:", m_altitudeSpin);
    fForm->addRow("True airspeed:", m_airspeedSpin);
    fForm->addRow("Internal fuel:", fuelRow);
    fForm->addRow("QNH:", m_kollsmanCombo);
    fForm->addRow(m_pitotHeatCheck);
    fForm->addRow(m_coldAndDarkCheck);
    layout->addWidget(ff);

    auto* path = new QLabel("Saved to " + Paths::settingsFile(), page);
    path->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(path);
    layout->addStretch();
    return page;
}

void LauncherWindow::applySettingsToUi() {
    const Settings& s = m_settings;
    m_glocCheck->setChecked(s.gloc);
    selectData(m_aiSkillCombo, s.aiSkill);
    m_infiniteFuelCheck->setChecked(s.infiniteFuel);
    m_invulnerableCheck->setChecked(s.invulnerable);

    const int res = m_resolutionCombo->findData(QSize(s.width, s.height));
    if (res >= 0) {
        m_resolutionCombo->setCurrentIndex(res);
    } else {
        m_resolutionCombo->addItem(QString("%1 × %2").arg(s.width).arg(s.height), QSize(s.width, s.height));
        m_resolutionCombo->setCurrentIndex(m_resolutionCombo->count() - 1);
    }
    m_fullscreenCheck->setChecked(s.fullscreen);
    m_vsyncCheck->setChecked(s.vsync);
    selectData(m_msaaCombo, s.msaa);

    m_altitudeSpin->setValue(s.altM);
    m_airspeedSpin->setValue(s.tasMps);
    m_fuelSlider->setValue(static_cast<int>(std::lround(s.fuelKg)));
    m_fuelValueLabel->setText(QString("%1 kg").arg(m_fuelSlider->value()));
    selectData(m_kollsmanCombo, s.qnhPa);
    m_pitotHeatCheck->setChecked(s.pitotHeat);
    m_coldAndDarkCheck->setChecked(s.coldDark);
}

void LauncherWindow::readSettingsFromUi() {
    Settings& s = m_settings;
    s.lastMission = m_missions->selectedId();
    s.gloc = m_glocCheck->isChecked();
    s.aiSkill = m_aiSkillCombo->currentData().toString();
    s.infiniteFuel = m_infiniteFuelCheck->isChecked();
    s.invulnerable = m_invulnerableCheck->isChecked();
    const QSize res = m_resolutionCombo->currentData().toSize();
    s.width = res.width();
    s.height = res.height();
    s.fullscreen = m_fullscreenCheck->isChecked();
    s.vsync = m_vsyncCheck->isChecked();
    s.msaa = m_msaaCombo->currentData().toInt();
    s.altM = m_altitudeSpin->value();
    s.tasMps = m_airspeedSpin->value();
    s.fuelKg = m_fuelSlider->value();
    s.qnhPa = m_kollsmanCombo->currentData().toDouble();
    s.pitotHeat = m_pitotHeatCheck->isChecked();
    s.coldDark = m_coldAndDarkCheck->isChecked();
}

bool LauncherWindow::saveSettings() {
    readSettingsFromUi();
    QString err;
    if (!m_settings.save(Paths::settingsFile(), &err)) {
        m_statusLabel->setText("Could not save settings: " + err);
        return false;
    }
    return true;
}

void LauncherWindow::saveScreenshots(const QString& prefix) {
    m_missions->selectById("gunnery_range");
    for (int i = 0; i < m_tabs->count(); ++i) {
        m_tabs->setCurrentIndex(i);
        grab().save(QString("%1-%2.png").arg(prefix).arg(i));
    }
}

void LauncherWindow::closeEvent(QCloseEvent* event) {
    saveSettings();
    event->accept();
}

void LauncherWindow::onLaunchSimulator() {
    if (m_simProcess->state() != QProcess::NotRunning) return;
    saveSettings();

    QStringList args;
    const QString mission = m_missions->selectedPath();
    if (!mission.isEmpty()) args << "--mission=" + mission;
    args << "--config=" + Paths::settingsFile();
    // The sim does not read --mission/--config yet, so keep passing the
    // free-flight initial conditions it understands today.
    args << QString("--alt=%1").arg(m_settings.altM) << QString("--tas=%1").arg(m_settings.tasMps)
         << QString("--fuel=%1").arg(m_settings.fuelKg) << QString("--qnh=%1").arg(m_settings.qnhPa)
         << QString("--pitot-heat=%1").arg(m_settings.pitotHeat ? 1 : 0)
         << QString("--cold-dark=%1").arg(m_settings.coldDark ? 1 : 0);

    m_simProcess->start(Paths::simBinary(), args);
}
