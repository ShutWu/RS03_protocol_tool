#pragma once

#include <QObject>
#include <QHash>
#include <QList>
#include <QString>

#include <functional>

#include "CanAdapter.h"
#include "CanConfig.h"
#include "RS03Parameter.h"
#include "RS03Protocol.h"

struct MotorProtocolStatus
{
    int motorId = -1;
    int logicalChannel = -1;
    MotorModel motorModel = MotorModel::Unknown;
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
    void loadConfig(const QString& toolConfigPath, const QString& robotYamlPath);
    void enumerateDevices();
    void openCan();
    void closeCan();
    void scanAll();
    void convertSelected(const QString& commaSeparatedMotorIds, int targetProtocol);
    void setMotorMechanicalZero(int motorId);

    void readMotorParameters(int motorId, const QString& commaSeparatedIndexes);
    void writeMotorParameter(int motorId, int parameterIndex, const QString& valueText, bool saveAfterWrite);
    void saveMotorParameters(int motorId);
    void writeBatchLoopGains(
        const QString& commaSeparatedMotorIds,
        const QString& currentKp,
        const QString& locationKp,
        const QString& speedKp,
        const QString& speedKi,
        bool saveAfterWrite);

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

    void parameterSessionStarted(
        int motorId,
        const QString& protocolName,
        int total,
        const QString& message);
    void parameterReadResult(
        int motorId,
        int parameterIndex,
        bool ok,
        const QString& value,
        const QString& rawHex,
        const QString& message);
    void parameterWriteResult(
        int motorId,
        int parameterIndex,
        bool ok,
        const QString& value,
        const QString& message);
    void parameterSessionFinished(int motorId, const QString& message);
    void batchGainMotorResult(int motorId, bool ok, const QString& message);
    void batchGainFinished(const QString& summary, const QString& failedMotorIds);

private:
    MotorProtocolStatus probeMotor(int motorId, bool allowMitStopFallback);
    bool waitForFrame(
        int logicalChannel,
        int timeoutMs,
        const std::function<bool(const VCI_CAN_OBJ&)>& matcher,
        VCI_CAN_OBJ* matchedFrame);
    bool waitForFrameVerbose(
        int logicalChannel,
        int timeoutMs,
        const std::function<bool(const VCI_CAN_OBJ&)>& matcher,
        VCI_CAN_OBJ* matchedFrame,
        const QString& context,
        int* observedFrameCount = nullptr);
    bool transmitWithLog(int logicalChannel, const VCI_CAN_OBJ& frame, const QString& purpose);
    bool issueSwitchCommand(
        const MotorProtocolStatus& status,
        RS03ProtocolType target,
        QString* uid,
        QString* error);
    bool issuePrivateSetMechanicalZeroCommand(
        const MotorProtocolStatus& status,
        QString* error);
    void emitMotorStatus(const MotorProtocolStatus& status);
    void setBusy(bool busy);
    QList<int> parseMotorIds(const QString& text) const;

    QList<uint16_t> parseParameterIndexes(const QString& text) const;
    bool prepareParameterSession(int motorId, MotorProtocolStatus* status, QString* error);
    bool stopMotorForParameterAccess(const MotorProtocolStatus& status, QString* error);
    bool enterMitParameterWriteMode(const MotorProtocolStatus& status, QString* error);
    bool restoreMitServoPositionMode(const MotorProtocolStatus& status, QString* error);
    bool readSingleParameter(
        const MotorProtocolStatus& status,
        const RS03ParameterDefinition& definition,
        QString* value,
        QString* rawHex,
        QByteArray* rawPayload,
        QString* error);
    bool writeSingleParameter(
        const MotorProtocolStatus& status,
        const RS03ParameterDefinition& definition,
        const QByteArray& payload,
        QString* error);
    bool writeParameterAndVerify(
        const MotorProtocolStatus& status,
        const RS03ParameterDefinition& definition,
        const QByteArray& payload,
        QString* verifiedValue,
        bool* acknowledged,
        QString* error);
    bool saveParametersInternal(
        const MotorProtocolStatus& status,
        QString* uid,
        QString* error);
    bool verifyParameterPayload(
        const MotorProtocolStatus& status,
        const RS03ParameterDefinition& definition,
        const QByteArray& expectedPayload,
        QString* readValue,
        QString* error);

    CanConfig config_;
    QString toolConfigPath_;
    QString robotConfigPath_;
    bool configReady_ = false;
    bool busy_ = false;
    CanAdapter adapter_;
    QHash<int, MotorProtocolStatus> motorStatus_;
};
