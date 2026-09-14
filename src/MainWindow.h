#pragma once

#include <QHash>
#include <QMainWindow>
#include <QPointer>
#include <QThread>

#include "CanConfig.h"

class CanWorker;
class BatchGainWindow;
class ParameterWindow;
class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QTableWidget;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(
        const QString& initialConfigPath,
        const QString& initialRobotConfigPath,
        QWidget* parent = nullptr);
    ~MainWindow() override;

private slots:
    void chooseConfigFile();
    void chooseRobotConfigFile();
    void onRobotSelectionChanged(int index);
    void loadConfig();
    void selectAllMotors();
    void scanAllMotors();
    void convertToMit();
    void convertToPrivate();
    void setMotorMechanicalZero(int motorId);
    void exportCsv();
    void openParameterWindow(int motorId);
    void openBatchGainWindow();

    void onConfigLoaded(bool ok, const QString& message);
    void onConnectionChanged(bool open, const QString& message);
    void onBusyChanged(bool busy);
    void onProgressChanged(int completed, int total, const QString& text);
    void onMotorUpdated(
        int motorId,
        int logicalChannel,
        bool online,
        const QString& activeProtocol,
        const QString& storedProtocol,
        const QString& detectionMethod,
        const QString& pendingText,
        const QString& resultText,
        const QString& uid);
    void appendLog(const QString& message);
    void showOperationFinished(const QString& message);

private:
    void buildUi();
    void populateRobotChoices();
    void populateRowsFromConfig();
    void closeModelSpecificWindows();
    QString selectedMotorIdsCsv() const;
    bool confirmConversion(const QString& targetName);
    void startConversion(int targetProtocol, const QString& targetName);
    int rowForMotorId(int motorId) const;
    void updateControls();
    void updateParameterWindows();
    static QString csvEscape(const QString& text);

    QString initialConfigPath_;
    QString initialRobotConfigPath_;
    CanConfig currentConfig_;
    bool localConfigReady_ = false;
    bool configReady_ = false;
    bool canOpen_ = false;
    bool busy_ = false;
    bool allSelected_ = false;

    QThread workerThread_;
    CanWorker* worker_ = nullptr;
    QHash<int, QPointer<ParameterWindow>> parameterWindows_;
    QPointer<BatchGainWindow> batchGainWindow_;

    QComboBox* robotComboBox_ = nullptr;
    QLineEdit* robotPathEdit_ = nullptr;
    QPushButton* robotBrowseButton_ = nullptr;
    QLabel* robotSummaryLabel_ = nullptr;
    QLineEdit* configPathEdit_ = nullptr;
    QPushButton* browseButton_ = nullptr;
    QPushButton* loadConfigButton_ = nullptr;
    QPushButton* enumerateButton_ = nullptr;
    QPushButton* openCanButton_ = nullptr;
    QPushButton* closeCanButton_ = nullptr;
    QPushButton* scanButton_ = nullptr;
    QPushButton* selectAllButton_ = nullptr;
    QPushButton* toMitButton_ = nullptr;
    QPushButton* toPrivateButton_ = nullptr;
    QPushButton* batchGainButton_ = nullptr;
    QPushButton* exportButton_ = nullptr;
    QCheckBox* safetyCheckBox_ = nullptr;
    QLabel* connectionLabel_ = nullptr;
    QLabel* deviceLabel_ = nullptr;
    QTableWidget* motorTable_ = nullptr;
    QProgressBar* progressBar_ = nullptr;
    QLabel* progressLabel_ = nullptr;
    QPlainTextEdit* logEdit_ = nullptr;
};
