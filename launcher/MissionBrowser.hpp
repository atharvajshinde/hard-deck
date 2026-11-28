#pragma once
#include <QJsonObject>
#include <QVector>
#include <QWidget>

class QListWidget;
class QTextBrowser;
class QLabel;

struct MissionEntry {
    QString path;
    QString id;
    QString title;
    QJsonObject json;
    QString error;  // non-empty if the file failed basic checks
};

class MissionBrowser : public QWidget {
    Q_OBJECT
public:
    explicit MissionBrowser(QWidget* parent = nullptr);
    void scan(const QString& dir);
    // Absolute path of the selected valid mission, or empty for free flight.
    QString selectedPath() const;
    QString selectedId() const;
    void selectById(const QString& id);

signals:
    void selectionChanged();

private:
    void showDetails();
    static QString briefingHtml(const MissionEntry& m);

    QVector<MissionEntry> m_missions;
    QListWidget* m_list{nullptr};
    QTextBrowser* m_briefing{nullptr};
    QLabel* m_dirLabel{nullptr};
};
