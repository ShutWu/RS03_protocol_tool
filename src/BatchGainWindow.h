#pragma once

#include <QDialog>
#include <QList>
#include <QString>

class QCheckBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTableWidget;

class BatchGainWindow : public QDialog
{
    Q_OBJECT

public:
    explicit BatchGainWindow(const QList<int>& onlineMotorIds, QWidget* parent = nullptr);
    void setExternalBusy(bool busy);

signals:
    void batchRequested(
        const QString& commaSeparatedMotorIds,
        const QString& currentKp,
        const QString& locationKp,
        const QString& speedKp,
        const QString& speedKi,
        bool saveAfterWrite);

public slots:
    void onMotorResult(int motorId, bool ok, const QString& message);
    void onBatchFinished(const QString& summary, const QString& failedMotorIds);

private slots:
    void startBatch();
    void retryFailed();
    void selectAllChanged(bool checked);

private:
    QString selectedMotorIds() const;
    void setSelectedMotorIds(const QString& commaSeparatedMotorIds);
    void updateControls();

    bool externalBusy_ = false;
    bool sessionBusy_ = false;
    QString failedMotorIds_;
    QLineEdit* locationKpEdit_ = nullptr;
    QLineEdit* speedKpEdit_ = nullptr;
    QLineEdit* speedKiEdit_ = nullptr;
    QLineEdit* currentKpEdit_ = nullptr;
    QCheckBox* selectAllCheckBox_ = nullptr;
    QCheckBox* saveCheckBox_ = nullptr;
    QCheckBox* authorizationCheckBox_ = nullptr;
    QTableWidget* table_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QPushButton* startButton_ = nullptr;
    QPushButton* retryButton_ = nullptr;
};
