#include "MissionBrowser.hpp"
#include <QDir>
#include <QFile>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QListWidget>
#include <QTextBrowser>
#include <QVBoxLayout>
#include <cmath>

namespace {
constexpr int kFreeFlightRow = 0;

// Light structural check; full validation lives in docs/schemas/mission.schema.json.
QString checkMission(const QJsonObject& o) {
    if (o["schema_version"].toInt() != 1) return "unsupported schema_version";
    for (const char* key : {"id", "title", "briefing"}) {
        if (!o[key].isString()) return QString("missing string '%1'").arg(key);
    }
    if (!o["player"].isObject()) return "missing 'player'";
    if (!o["objectives"].isArray() || o["objectives"].toArray().isEmpty()) return "missing 'objectives'";
    return {};
}
}  // namespace

MissionBrowser::MissionBrowser(QWidget* parent) : QWidget(parent) {
    auto* outer = new QVBoxLayout(this);
    auto* row = new QHBoxLayout();
    m_list = new QListWidget(this);
    m_list->setMinimumWidth(220);
    m_briefing = new QTextBrowser(this);
    row->addWidget(m_list, 1);
    row->addWidget(m_briefing, 2);
    outer->addLayout(row);
    m_dirLabel = new QLabel(this);
    m_dirLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    outer->addWidget(m_dirLabel);

    connect(m_list, &QListWidget::currentRowChanged, this, [this] {
        showDetails();
        emit selectionChanged();
    });
}

void MissionBrowser::scan(const QString& dir) {
    m_missions.clear();
    m_list->clear();
    m_list->addItem("Free flight (no mission)");

    if (dir.isEmpty()) {
        m_dirLabel->setText("No mission directory found (use --missions-dir=PATH).");
    } else {
        m_dirLabel->setText("Missions: " + dir);
        const QFileInfoList files = QDir(dir).entryInfoList({"*.json"}, QDir::Files, QDir::Name);
        for (const QFileInfo& fi : files) {
            MissionEntry m;
            m.path = fi.absoluteFilePath();
            QFile f(m.path);
            QJsonParseError perr{};
            if (f.open(QIODevice::ReadOnly)) {
                const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &perr);
                if (perr.error != QJsonParseError::NoError) m.error = perr.errorString();
                else if (!doc.isObject()) m.error = "not a JSON object";
                else {
                    m.json = doc.object();
                    m.error = checkMission(m.json);
                }
            } else {
                m.error = f.errorString();
            }
            m.id = m.json["id"].toString(fi.baseName());
            m.title = m.json["title"].toString(fi.fileName());
            auto* item = new QListWidgetItem(m.error.isEmpty() ? m.title : m.title + "  (invalid)");
            if (!m.error.isEmpty()) item->setForeground(Qt::red);
            m_list->addItem(item);
            m_missions.push_back(std::move(m));
        }
    }
    m_list->setCurrentRow(kFreeFlightRow);
}

QString MissionBrowser::selectedPath() const {
    const int i = m_list->currentRow() - 1;
    if (i < 0 || i >= m_missions.size() || !m_missions[i].error.isEmpty()) return {};
    return m_missions[i].path;
}

QString MissionBrowser::selectedId() const {
    const int i = m_list->currentRow() - 1;
    return (i < 0 || i >= m_missions.size()) ? QString() : m_missions[i].id;
}

void MissionBrowser::selectById(const QString& id) {
    for (int i = 0; i < m_missions.size(); ++i) {
        if (m_missions[i].id == id) {
            m_list->setCurrentRow(i + 1);
            return;
        }
    }
}

void MissionBrowser::showDetails() {
    const int i = m_list->currentRow() - 1;
    if (i < 0 || i >= m_missions.size()) {
        m_briefing->setHtml("<h2>Free flight</h2><p>No mission. Initial conditions come from the "
                            "<b>Free flight</b> section of the Settings tab.</p>");
        return;
    }
    const MissionEntry& m = m_missions[i];
    if (!m.error.isEmpty()) {
        m_briefing->setHtml(QString("<h2>%1</h2><p style='color:red'>Invalid mission file: %2</p><p>%3</p>")
                                .arg(m.title.toHtmlEscaped(), m.error.toHtmlEscaped(), m.path.toHtmlEscaped()));
        return;
    }
    m_briefing->setHtml(briefingHtml(m));
}

QString MissionBrowser::briefingHtml(const MissionEntry& m) {
    const QJsonObject& o = m.json;
    QString html = "<h2>" + m.title.toHtmlEscaped() + "</h2>";
    if (o.contains("category")) html += "<p><i>" + o["category"].toString().toHtmlEscaped() + "</i></p>";
    for (const QString& para : o["briefing"].toString().split("\n\n"))
        html += "<p>" + para.toHtmlEscaped().replace("\n", "<br>") + "</p>";

    html += "<h3>Objectives</h3><ul>";
    for (const QJsonValue& v : o["objectives"].toArray()) {
        const QJsonObject obj = v.toObject();
        const bool primary = obj["primary"].toBool(true);
        html += "<li>" + obj["description"].toString().toHtmlEscaped() + (primary ? "" : " <i>(secondary)</i>") + "</li>";
    }
    html += "</ul>";

    const QJsonArray flights = o["flights"].toArray();
    if (!flights.isEmpty()) {
        html += "<h3>Flights</h3><ul>";
        for (const QJsonValue& v : flights) {
            const QJsonObject f = v.toObject();
            html += QString("<li>%1 × %2 (%3, %4)</li>")
                        .arg(f["count"].toInt(1))
                        .arg(f["type"].toString().toHtmlEscaped(), f["side"].toString().toHtmlEscaped(),
                             f["skill"].toString("regular").toHtmlEscaped());
        }
        html += "</ul>";
    }

    const QJsonObject player = o["player"].toObject();
    const QJsonObject load = player["loadout"].toObject();
    const QJsonObject spawn = player["spawn"].toObject();
    const QJsonArray pos = spawn["position_ned_m"].toArray();
    html += "<h3>Player</h3><ul>";
    if (pos.size() == 3) html += QString("<li>Altitude %1 m, %2 m/s TAS</li>").arg(-pos[2].toDouble()).arg(spawn["tas_mps"].toDouble());
    if (player.contains("fuel_kg")) html += QString("<li>Fuel %1 kg</li>").arg(player["fuel_kg"].toDouble());
    if (load.contains("gun_rounds")) html += QString("<li>Gun: %1 rounds</li>").arg(load["gun_rounds"].toInt());
    html += "</ul>";

    if (o.contains("time_limit_s"))
        html += QString("<p>Time limit: %1 min</p>").arg(std::lround(o["time_limit_s"].toDouble() / 60.0));
    return html;
}
