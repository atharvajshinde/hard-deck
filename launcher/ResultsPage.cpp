#include "ResultsPage.hpp"
#include <QDir>
#include <QFile>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QTextBrowser>
#include <QVBoxLayout>
#include <cmath>

namespace {
QJsonObject readJson(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};
    return QJsonDocument::fromJson(f.readAll()).object();
}

QString formatDuration(double s) {
    const int total = static_cast<int>(s);
    return QString("%1:%2").arg(total / 60).arg(total % 60, 2, 10, QChar('0'));
}
}  // namespace

ResultsPage::ResultsPage(const QString& dir, QWidget* parent) : QWidget(parent), m_dir(dir) {
    auto* layout = new QVBoxLayout(this);
    m_table = new QTableWidget(0, 7, this);
    m_table->setHorizontalHeaderLabels({"Date (UTC)", "Mission", "Outcome", "Time", "Kills", "Hits/Shots", "Score"});
    m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setStretchLastSection(true);
    m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_table->verticalHeader()->hide();
    layout->addWidget(m_table, 2);

    m_details = new QTextBrowser(this);
    layout->addWidget(m_details, 1);

    auto* bottom = new QHBoxLayout();
    m_status = new QLabel(this);
    m_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto* refreshButton = new QPushButton("Refresh", this);
    bottom->addWidget(m_status, 1);
    bottom->addWidget(refreshButton);
    layout->addLayout(bottom);

    connect(refreshButton, &QPushButton::clicked, this, &ResultsPage::refresh);
    connect(m_table, &QTableWidget::currentCellChanged, this, [this](int row, int, int, int) { showDetails(row); });
    refresh();
}

void ResultsPage::refresh() {
    m_paths.clear();
    m_table->setRowCount(0);
    m_details->clear();

    // Newest first: file names start with the UTC timestamp.
    const QFileInfoList files = QDir(m_dir).entryInfoList({"*.json"}, QDir::Files, QDir::Name | QDir::Reversed);
    for (const QFileInfo& fi : files) {
        const QJsonObject r = readJson(fi.absoluteFilePath());
        if (r["schema_version"].toInt() != 1) continue;

        int shots = 0;
        int hits = 0;
        const QJsonObject weapons = r["weapons"].toObject();
        for (auto it = weapons.begin(); it != weapons.end(); ++it) {
            shots += it->toObject()["shots"].toInt();
            hits += it->toObject()["hits"].toInt();
        }
        const QString mission = r["mission_title"].toString(r["mission_id"].toString());
        const QStringList cells{
            r["started_utc"].toString().replace('T', ' ').remove('Z'),
            mission,
            r["outcome"].toString(),
            formatDuration(r["duration_s"].toDouble()),
            QString::number(r["kills"].toArray().size()),
            QString("%1/%2").arg(hits).arg(shots),
            QString::number(r["score"].toInt()),
        };
        const int row = m_table->rowCount();
        m_table->insertRow(row);
        for (int c = 0; c < cells.size(); ++c) m_table->setItem(row, c, new QTableWidgetItem(cells[c]));
        m_paths << fi.absoluteFilePath();
    }
    if (!m_paths.isEmpty()) m_table->selectRow(0);
    m_status->setText(m_paths.isEmpty() ? QString("No results yet in %1").arg(m_dir)
                                        : QString("%1 result(s) in %2").arg(m_paths.size()).arg(m_dir));
}

void ResultsPage::showDetails(int row) {
    if (row < 0 || row >= m_paths.size()) {
        m_details->clear();
        return;
    }
    const QJsonObject r = readJson(m_paths[row]);
    QString html = QString("<h3>%1: %2</h3>")
                       .arg(r["mission_title"].toString(r["mission_id"].toString()).toHtmlEscaped(),
                            r["outcome"].toString().toHtmlEscaped());
    html += QString("<p>Score %1 &middot; time %2 &middot; damage taken %3%</p>")
                .arg(r["score"].toInt())
                .arg(formatDuration(r["duration_s"].toDouble()))
                .arg(std::round(r["damage_taken"].toDouble() * 100.0));
    const QJsonObject weapons = r["weapons"].toObject();
    if (!weapons.isEmpty()) {
        html += "<p><b>Weapons</b><br>";
        for (auto it = weapons.begin(); it != weapons.end(); ++it)
            html += QString("%1: %2 hits / %3 shots<br>")
                        .arg(it.key().toHtmlEscaped())
                        .arg(it->toObject()["hits"].toInt())
                        .arg(it->toObject()["shots"].toInt());
        html += "</p>";
    }
    const QJsonArray kills = r["kills"].toArray();
    if (!kills.isEmpty()) {
        html += "<p><b>Kills</b><br>";
        for (const QJsonValue& v : kills) {
            const QJsonObject k = v.toObject();
            html += QString("%1 with %2 at %3<br>")
                        .arg(k["target"].toString().toHtmlEscaped(), k["weapon"].toString().toHtmlEscaped(),
                             formatDuration(k["time_s"].toDouble()));
        }
        html += "</p>";
    }
    const QJsonArray objectives = r["objectives"].toArray();
    if (!objectives.isEmpty()) {
        html += "<p><b>Objectives</b><br>";
        for (const QJsonValue& v : objectives) {
            const QJsonObject o = v.toObject();
            html += QString("%1 %2<br>").arg(o["complete"].toBool() ? "&#10003;" : "&#10007;", o["id"].toString().toHtmlEscaped());
        }
        html += "</p>";
    }
    m_details->setHtml(html);
}
