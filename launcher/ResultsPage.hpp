#pragma once
#include <QWidget>

class QTableWidget;
class QTextBrowser;
class QLabel;

// Lists results.json files written by the sim (docs/schemas/results.schema.json).
class ResultsPage : public QWidget {
    Q_OBJECT
public:
    explicit ResultsPage(const QString& dir, QWidget* parent = nullptr);
    void refresh();

private:
    void showDetails(int row);

    QString m_dir;
    QStringList m_paths;
    QTableWidget* m_table{nullptr};
    QTextBrowser* m_details{nullptr};
    QLabel* m_status{nullptr};
};
