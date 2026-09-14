#pragma once

#include <QDialog>
#include <QList>
#include <QString>

#include "MotorModel.h"

class QCheckBox;
class QLabel;
class QLineEdit;
class QProgressBar;
class QPushButton;
class QTableWidget;

class ParameterWindow : public QDialog
{
    Q_OBJECT

public:
    explicit ParameterWindow(int motorId, MotorModel motorModel, QWidget* parent = nullptr);

    int motorId() const;
    void setCanAvailable(bool available);
    void setExternalBusy(bool busy);
    void setInitialProtocolText(const QString& protocolText);

signals:
    void readRequested(int motorId, const QString& commaSeparatedIndexes);
    void writeRequested(int motorId, int parameterIndex, const QString& valueText, bool saveAfterWrite);
    void saveRequested(int motorId);

public slots:
    void onParameterSessionStarted(
        int motorId,
        const QString& protocolName,
        int total,
        const QString& message);
    void onParameterReadResult(
        int motorId,
        int parameterIndex,
        bool ok,
        const QString& value,
        const QString& rawHex,
        const QString& message);
    void onParameterWriteResult(
        int motorId,
        int parameterIndex,
        bool ok,
        const QString& value,
        const QString& message);
    void onParameterSessionFinished(int motorId, const QString& message);

private slots:
    void readAll();
    void readSelected();
    void writeCurrent();
    void saveParameters();
    void exportCsv();
    void filterRows(const QString& text);

private:
    void buildUi();
    void populateTable();
    void updateControls();
    QString indexesForRows(const QList<int>& rows) const;
    QList<int> selectedRows() const;
    QList<int> readableRows(const QList<int>& rows) const;
    int rowForIndex(int parameterIndex) const;
    static QString csvEscape(const QString& text);

    int motorId_ = -1;
    MotorModel motorModel_ = MotorModel::Unknown;
    bool canAvailable_ = false;
    bool externalBusy_ = false;
    bool sessionBusy_ = false;

    QLabel* protocolLabel_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLineEdit* filterEdit_ = nullptr;
    QPushButton* readAllButton_ = nullptr;
    QPushButton* readSelectedButton_ = nullptr;
    QPushButton* writeButton_ = nullptr;
    QPushButton* saveButton_ = nullptr;
    QPushButton* exportButton_ = nullptr;
    QCheckBox* saveAfterWriteCheckBox_ = nullptr;
    QCheckBox* allowHighRiskCheckBox_ = nullptr;
    QTableWidget* table_ = nullptr;
    QProgressBar* progressBar_ = nullptr;
};
