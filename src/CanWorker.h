#pragma once

#include <QObject>
#include <QHash>
#include <QList>
#include <QString>

#include <functional>

#include "CanAdapter.h"
#include "CanConfig.h"
#include "RS03Protocol.h"

struct MotorProtocolStatus
{
    int motorId = -1;
    int logicalChannel = -1;
    bool online = false;
    RS03ProtocolType activeProtocol = RS03ProtocolType::Unknown;
    int storedProtocol = -1;
    QString detectionMethod;
    QString pendingText;
    QString resultText;
    QString uid;
};

class CanWorker : public QObject
{
    Q_OBJECT

public:
    explicit CanWorker(QObject* parent = nullptr);
    ~CanWorker() override;

public slots:
    void loadConfig(const QString& path);
    void enumerateDevices();
    void openCan();
    void closeCan();
    void scanAll();
    void convertSelected(const QString& commaSeparatedMotorIds, int targetProtocol);

signals:
    void configLoaded(bool ok, const QString& message);
    void deviceSummary(const QString& summary);
    void connectionChanged(bool open, const QString& message);
    void busyChanged(bool busy);
    void progressChanged(int completed, int total, const QString& text);
    void motorUpdated(
        int motorId,
        int logicalChannel,
        bool online,
        const QString& activeProtocol,
        const QString& storedProtocol,
        const QString& detectionMethod,
        const QString& pendingText,
        const QString& resultText,
        const QString& uid);
    void logMessage(const QString& message);
    void operationFinished(const QString& message);

private:
    MotorProtocolStatus probeMotor(int motorId, bool allowMitStopFallback);
    bool waitForFrame(
        int logicalChannel,
        int timeoutMs,
        const std::function<bool(const VCI_CAN_OBJ&)>& matcher,
        VCI_CAN_OBJ* matchedFrame);
    bool transmitWithLog(int logicalChannel, const VCI_CAN_OBJ& frame, const QString& purpose);
    bool issueSwitchCommand(
        const MotorProtocolStatus& status,
        RS03ProtocolType target,
        QString* uid,
        QString* error);
    void emitMotorStatus(const MotorProtocolStatus& status);
    void setBusy(bool busy);
    QList<int> parseMotorIds(const QString& text) const;

    CanConfig config_;
    QString configPath_;
    bool configReady_ = false;
    bool busy_ = false;
    CanAdapter adapter_;
    QHash<int, MotorProtocolStatus> motorStatus_;
};
