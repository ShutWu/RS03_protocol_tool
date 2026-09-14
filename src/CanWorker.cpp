#include "CanWorker.h"

#include <QByteArray>
#include <QElapsedTimer>
#include <QRegularExpression>
#include <QStringList>
#include <QSet>
#include <QThread>

#include <algorithm>
#include <cstring>

CanWorker::CanWorker(QObject* parent)
    : QObject(parent)
{
}

CanWorker::~CanWorker()
{
    adapter_.close();
}

void CanWorker::setBusy(const bool busy)
{
    busy_ = busy;
    emit busyChanged(busy);
}

void CanWorker::loadConfig(const QString& toolConfigPath, const QString& robotYamlPath)
{
    if (busy_)
    {
        emit configLoaded(false, QStringLiteral("当前操作尚未结束，无法加载配置。"));
        return;
    }

    CanConfig loaded;
    QString error;
    if (!CanConfig::loadFromFiles(toolConfigPath, robotYamlPath, &loaded, &error))
    {
        configReady_ = false;
        emit configLoaded(false, error);
        return;
    }

    if (adapter_.isOpen())
    {
        adapter_.close();
        emit connectionChanged(false, QStringLiteral("配置已变更，CAN 已关闭。"));
    }

    config_ = loaded;
    toolConfigPath_ = toolConfigPath;
    robotConfigPath_ = robotYamlPath;
    configReady_ = true;
    motorStatus_.clear();

    emit configLoaded(
        true,
        QStringLiteral("配置加载成功。机器人 %1，CAN 盒 %2 个，逻辑通道 %3 个，关节电机 18 个。")
            .arg(config_.robotId)
            .arg(config_.deviceSerialNumbers.size())
            .arg(config_.logicalChannels.size()));
}

void CanWorker::enumerateDevices()
{
    if (busy_)
    {
        return;
    }

    setBusy(true);
    QString error;
    const QVector<CanDeviceInfo> devices = adapter_.enumerateDevices(&error);
    if (devices.isEmpty())
    {
        emit deviceSummary(error);
        emit logMessage(error);
        setBusy(false);
        return;
    }

    QStringList lines;
    lines << QStringLiteral("检测到 %1 个 CAN 盒：").arg(devices.size());
    for (const CanDeviceInfo& device : devices)
    {
        lines << QStringLiteral("DeviceInd=%1  Serial=%2  HW=%3  CAN数=%4")
                     .arg(device.runtimeIndex)
                     .arg(device.serialNumber)
                     .arg(device.hardwareType.isEmpty() ? QStringLiteral("-") : device.hardwareType)
                     .arg(device.channelCount);
    }

    const QString summary = lines.join(QLatin1Char('\n'));
    emit deviceSummary(summary);
    emit logMessage(summary);
    setBusy(false);
}

void CanWorker::openCan()
{
    if (busy_)
    {
        return;
    }
    if (!configReady_)
    {
        emit connectionChanged(false, QStringLiteral("请先加载有效配置。"));
        return;
    }

    setBusy(true);
    QString error;
    if (!adapter_.open(config_, &error))
    {
        emit connectionChanged(false, error);
        emit logMessage(error);
        setBusy(false);
        return;
    }

    const QString message = QStringLiteral("CAN 打开成功，波特率 1 Mbps。已按序列号绑定 %1 个 CAN 盒。")
                                .arg(config_.deviceSerialNumbers.size());
    emit connectionChanged(true, message);
    emit logMessage(message);
    setBusy(false);
}

void CanWorker::closeCan()
{
    adapter_.close();
    emit connectionChanged(false, QStringLiteral("CAN 已关闭。"));
}

bool CanWorker::transmitWithLog(
    const int logicalChannel,
    const VCI_CAN_OBJ& frame,
    const QString& purpose)
{
    QString error;
    if (!adapter_.transmit(logicalChannel, frame, &error))
    {
        emit logMessage(QStringLiteral("%1失败：%2").arg(purpose, error));
        return false;
    }

    emit logMessage(QStringLiteral("%1  %2  %3")
                        .arg(purpose)
                        .arg(config_.logicalChannelName(logicalChannel))
                        .arg(RS03Protocol::frameToString(frame)));
    return true;
}

bool CanWorker::waitForFrame(
    const int logicalChannel,
    const int timeoutMs,
    const std::function<bool(const VCI_CAN_OBJ&)>& matcher,
    VCI_CAN_OBJ* matchedFrame)
{
    QElapsedTimer timer;
    timer.start();

    while (timer.elapsed() < timeoutMs)
    {
        QString error;
        const QVector<VCI_CAN_OBJ> frames = adapter_.receive(logicalChannel, 256, &error);
        if (!error.isEmpty())
        {
            emit logMessage(error);
        }

        for (const VCI_CAN_OBJ& frame : frames)
        {
            if (matcher(frame))
            {
                if (matchedFrame != nullptr)
                {
                    *matchedFrame = frame;
                }
                emit logMessage(QStringLiteral("收到匹配帧  %1  %2")
                                    .arg(config_.logicalChannelName(logicalChannel))
                                    .arg(RS03Protocol::frameToString(frame)));
                return true;
            }
        }

        QThread::msleep(1);
    }

    return false;
}

bool CanWorker::waitForFrameVerbose(
    const int logicalChannel,
    const int timeoutMs,
    const std::function<bool(const VCI_CAN_OBJ&)>& matcher,
    VCI_CAN_OBJ* matchedFrame,
    const QString& context,
    int* observedFrameCount)
{
    QElapsedTimer timer;
    timer.start();

    int observed = 0;
    int logged = 0;
    const int maxLogs = config_.parameterTransaction.maxUnmatchedFrameLogs;

    while (timer.elapsed() < timeoutMs)
    {
        QString receiveError;
        const QVector<VCI_CAN_OBJ> frames = adapter_.receive(logicalChannel, 256, &receiveError);
        if (!receiveError.isEmpty())
        {
            emit logMessage(QStringLiteral("%1：%2").arg(context, receiveError));
        }

        for (const VCI_CAN_OBJ& frame : frames)
        {
            ++observed;
            if (matcher(frame))
            {
                if (matchedFrame != nullptr)
                {
                    *matchedFrame = frame;
                }
                if (observedFrameCount != nullptr)
                {
                    *observedFrameCount = observed;
                }
                emit logMessage(QStringLiteral("%1 收到匹配帧  %2  %3")
                                    .arg(context)
                                    .arg(config_.logicalChannelName(logicalChannel))
                                    .arg(RS03Protocol::frameToString(frame)));
                return true;
            }

            if (logged < maxLogs)
            {
                emit logMessage(QStringLiteral("%1 收到未匹配帧  %2  %3")
                                    .arg(context)
                                    .arg(config_.logicalChannelName(logicalChannel))
                                    .arg(RS03Protocol::frameToString(frame)));
                ++logged;
            }
        }

        QThread::msleep(1);
    }

    if (observedFrameCount != nullptr)
    {
        *observedFrameCount = observed;
    }

    if (observed > logged)
    {
        emit logMessage(QStringLiteral("%1 超时。等待期间共收到 %2 帧，其中 %3 帧未逐条记录。")
                            .arg(context)
                            .arg(observed)
                            .arg(observed - logged));
    }
    else
    {
        emit logMessage(QStringLiteral("%1 超时。等待期间共收到 %2 帧。")
                            .arg(context)
                            .arg(observed));
    }
    return false;
}


MotorProtocolStatus CanWorker::probeMotor(
    const int motorId,
    const bool allowMitStopFallback)
{
    MotorProtocolStatus status;
    status.motorId = motorId;
    status.logicalChannel = config_.logicalChannelForMotor(motorId);
    status.motorModel = config_.motorModelForMotor(motorId);
    status.storedProtocol = -1;

    if (status.logicalChannel < 0)
    {
        status.resultText = QStringLiteral("配置中找不到电机通道");
        return status;
    }
    if (!MotorModels::isRobStride(status.motorModel))
    {
        status.resultText = QStringLiteral("机器人配置中的电机型号不是 RS03/RS04");
        return status;
    }

    adapter_.drain(status.logicalChannel, 512);

    const int timeout = config_.scan.replyTimeoutMs;
    const int retries = config_.scan.retries;
    const int gap = config_.scan.interCommandGapMs;

    // 活动协议只通过各协议的停止帧及其标准反馈进行判断。
    // 不再错误地使用0x2025作为公开单参数索引。
    for (int attempt = 1; attempt <= retries; ++attempt)
    {
        const VCI_CAN_OBJ stop = RS03Protocol::makePrivateStopFrame(motorId, config_.hostId);
        if (!transmitWithLog(
                status.logicalChannel,
                stop,
                QStringLiteral("电机 %1 私有协议停止探测，尝试 %2/%3")
                    .arg(motorId)
                    .arg(attempt)
                    .arg(retries)))
        {
            continue;
        }

        VCI_CAN_OBJ reply{};
        const bool found = waitForFrame(
            status.logicalChannel,
            timeout,
            [motorId, this](const VCI_CAN_OBJ& frame)
            {
                return RS03Protocol::isPrivateFeedbackReply(frame, motorId, config_.hostId);
            },
            &reply);

        if (found)
        {
            status.online = true;
            status.activeProtocol = RS03ProtocolType::Private;
            status.detectionMethod = QStringLiteral("私有协议停止帧回包");
            status.resultText = QStringLiteral("在线");
            return status;
        }

        QThread::msleep(static_cast<unsigned long>(gap));
    }

    if (allowMitStopFallback)
    {
        for (int attempt = 1; attempt <= retries; ++attempt)
        {
            const VCI_CAN_OBJ stop = RS03Protocol::makeMitStopFrame(motorId);
            if (!transmitWithLog(
                    status.logicalChannel,
                    stop,
                    QStringLiteral("电机 %1 MIT 停止探测，尝试 %2/%3")
                        .arg(motorId)
                        .arg(attempt)
                        .arg(retries)))
            {
                continue;
            }

            VCI_CAN_OBJ reply{};
            const bool found = waitForFrame(
                status.logicalChannel,
                timeout,
                [motorId, this](const VCI_CAN_OBJ& frame)
                {
                    return RS03Protocol::isMitStatusOrFeedbackReply(
                        frame,
                        motorId,
                        config_.hostId);
                },
                &reply);

            if (found)
            {
                status.online = true;
                status.activeProtocol = RS03ProtocolType::Mit;
                status.detectionMethod = QStringLiteral("MIT 停止帧回包");
                status.resultText = QStringLiteral("在线");
                return status;
            }

            QThread::msleep(static_cast<unsigned long>(gap));
        }
    }

    status.online = false;
    status.activeProtocol = RS03ProtocolType::Unknown;
    status.detectionMethod = QStringLiteral("无响应");
    status.resultText = QStringLiteral("离线或协议不匹配");
    return status;
}

void CanWorker::emitMotorStatus(const MotorProtocolStatus& status)
{
    const QString stored = status.storedProtocol < 0
        ? QStringLiteral("-")
        : RS03Protocol::protocolNameFromStoredValue(status.storedProtocol);

    emit motorUpdated(
        status.motorId,
        status.logicalChannel,
        status.online,
        RS03Protocol::protocolName(status.activeProtocol),
        stored,
        status.detectionMethod,
        status.pendingText,
        status.resultText,
        status.uid);
}

void CanWorker::scanAll()
{
    if (busy_)
    {
        return;
    }
    if (!adapter_.isOpen())
    {
        emit operationFinished(QStringLiteral("请先打开 CAN。"));
        return;
    }

    setBusy(true);
    emit logMessage(QStringLiteral("开始扫描机器人 %1 的 18 个 RobStride 关节电机。型号按机器人 YAML 实际数组确定，活动协议通过私有协议和 MIT 停止帧回包判断。")
                        .arg(config_.robotId));

    for (int id = 1; id <= 18; ++id)
    {
        emit progressChanged(id - 1, 18, QStringLiteral("扫描电机 %1").arg(id));
        MotorProtocolStatus status = probeMotor(id, true);
        motorStatus_.insert(id, status);
        emitMotorStatus(status);
        emit progressChanged(id, 18, QStringLiteral("已扫描电机 %1").arg(id));
    }

    int online = 0;
    int privateCount = 0;
    int mitCount = 0;
    for (const MotorProtocolStatus& status : motorStatus_)
    {
        if (status.online)
        {
            ++online;
        }
        if (status.activeProtocol == RS03ProtocolType::Private)
        {
            ++privateCount;
        }
        else if (status.activeProtocol == RS03ProtocolType::Mit)
        {
            ++mitCount;
        }
    }

    const QString result = QStringLiteral("扫描完成。在线 %1/18，私有协议 %2，MIT %3，未识别 %4。")
                               .arg(online)
                               .arg(privateCount)
                               .arg(mitCount)
                               .arg(18 - privateCount - mitCount);
    emit logMessage(result);
    emit operationFinished(result);
    setBusy(false);
}

QList<int> CanWorker::parseMotorIds(const QString& text) const
{
    QList<int> ids;
    QSet<int> unique;
    const QStringList tokens = text.split(QRegularExpression(QStringLiteral("[,;\\s]+")), Qt::SkipEmptyParts);
    for (const QString& token : tokens)
    {
        bool ok = false;
        const int id = token.toInt(&ok);
        if (ok && id >= 1 && id <= 18 && !unique.contains(id))
        {
            unique.insert(id);
            ids.push_back(id);
        }
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

bool CanWorker::issueSwitchCommand(
    const MotorProtocolStatus& status,
    const RS03ProtocolType target,
    QString* uid,
    QString* error)
{
    const int id = status.motorId;
    const int logical = status.logicalChannel;

    VCI_CAN_OBJ stop{};
    VCI_CAN_OBJ command{};
    std::function<bool(const VCI_CAN_OBJ&)> ackMatcher;

    if (status.activeProtocol == RS03ProtocolType::Private)
    {
        stop = RS03Protocol::makePrivateStopFrame(id, config_.hostId);
        command = RS03Protocol::makePrivateSwitchProtocolFrame(id, config_.hostId, target);
        ackMatcher = [id](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isPrivateSwitchAck(frame, id);
        };
    }
    else if (status.activeProtocol == RS03ProtocolType::Mit)
    {
        stop = RS03Protocol::makeMitStopFrame(id);
        command = RS03Protocol::makeMitSwitchProtocolFrame(id, target);
        ackMatcher = [id, target](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isMitSwitchAck(frame, id, target);
        };
    }
    else
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("当前活动协议未知，拒绝写入。");
        }
        return false;
    }

    if (!transmitWithLog(logical, stop, QStringLiteral("停止电机 %1").arg(id)))
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("停止帧发送失败。");
        }
        return false;
    }

    QThread::msleep(static_cast<unsigned long>(std::max(3, config_.scan.interCommandGapMs)));

    for (int attempt = 1; attempt <= config_.scan.retries; ++attempt)
    {
        if (!transmitWithLog(
                logical,
                command,
                QStringLiteral("电机 %1 写入目标协议 %2，尝试 %3/%4")
                    .arg(id)
                    .arg(RS03Protocol::protocolName(target))
                    .arg(attempt)
                    .arg(config_.scan.retries)))
        {
            continue;
        }

        VCI_CAN_OBJ ack{};
        if (waitForFrame(
                logical,
                std::max(80, config_.scan.replyTimeoutMs * 2),
                ackMatcher,
                &ack))
        {
            if (uid != nullptr)
            {
                *uid = RS03Protocol::uidToHex(ack);
            }
            return true;
        }

        QThread::msleep(static_cast<unsigned long>(config_.scan.interCommandGapMs));
    }

    if (error != nullptr)
    {
        *error = QStringLiteral("未收到协议切换确认帧。目标值可能未写入，请勿直接假定成功。");
    }
    return false;
}

bool CanWorker::issuePrivateSetMechanicalZeroCommand(
    const MotorProtocolStatus& status,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Private)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("当前不是私有协议，拒绝发送通信类型6机械置零命令。");
        }
        return false;
    }

    const int id = status.motorId;
    const int logical = status.logicalChannel;
    const VCI_CAN_OBJ command =
        RS03Protocol::makePrivateSetMechanicalZeroFrame(id, config_.hostId);

    const auto matcher = [id, this](const VCI_CAN_OBJ& frame)
    {
        return RS03Protocol::isPrivateFeedbackReply(frame, id, config_.hostId);
    };

    adapter_.drain(logical, 512);
    for (int attempt = 1; attempt <= config_.parameterTransaction.retries; ++attempt)
    {
        const QString context = QStringLiteral(
            "设置电机 %1 私有协议机械零位，尝试 %2/%3")
                                    .arg(id)
                                    .arg(attempt)
                                    .arg(config_.parameterTransaction.retries);
        if (!transmitWithLog(logical, command, context))
        {
            if (attempt < config_.parameterTransaction.retries)
            {
                QThread::msleep(static_cast<unsigned long>(
                    config_.parameterTransaction.retryGapMs));
            }
            continue;
        }

        VCI_CAN_OBJ reply{};
        int observed = 0;
        if (waitForFrameVerbose(
                logical,
                config_.parameterTransaction.parameterReplyTimeoutMs,
                matcher,
                &reply,
                context,
                &observed))
        {
            emit logMessage(QStringLiteral(
                "电机 %1 私有协议通信类型6机械零位应答已确认。")
                                .arg(id));
            return true;
        }

        if (attempt < config_.parameterTransaction.retries)
        {
            QThread::msleep(static_cast<unsigned long>(
                config_.parameterTransaction.retryGapMs));
        }
    }

    if (error != nullptr)
    {
        *error = QStringLiteral(
            "未收到私有协议通信类型6对应的通信类型2反馈，不能确认机械零位已写入。");
    }
    return false;
}

void CanWorker::convertSelected(
    const QString& commaSeparatedMotorIds,
    const int targetProtocol)
{
    if (busy_)
    {
        return;
    }
    if (!adapter_.isOpen())
    {
        emit operationFinished(QStringLiteral("请先打开 CAN。"));
        return;
    }

    const RS03ProtocolType target = static_cast<RS03ProtocolType>(targetProtocol);
    if (target != RS03ProtocolType::Private && target != RS03ProtocolType::Mit)
    {
        emit operationFinished(QStringLiteral("本工具只允许批量切换到私有协议或 MIT 协议。"));
        return;
    }

    const QList<int> ids = parseMotorIds(commaSeparatedMotorIds);
    if (ids.isEmpty())
    {
        emit operationFinished(QStringLiteral("没有选中有效的电机 ID。"));
        return;
    }

    setBusy(true);
    emit logMessage(QStringLiteral("开始将 %1 个电机切换到 %2。每台电机先停止，再写入协议切换命令。")
                        .arg(ids.size())
                        .arg(RS03Protocol::protocolName(target)));

    int successCount = 0;
    int skippedCount = 0;
    int failedCount = 0;

    for (int index = 0; index < ids.size(); ++index)
    {
        const int id = ids.at(index);
        emit progressChanged(index, ids.size(), QStringLiteral("处理电机 %1").arg(id));

        MotorProtocolStatus status = probeMotor(id, true);
        motorStatus_.insert(id, status);

        if (!status.online)
        {
            status.resultText = QStringLiteral("切换失败：电机无响应");
            ++failedCount;
            motorStatus_.insert(id, status);
            emitMotorStatus(status);
            emit progressChanged(index + 1, ids.size(), QStringLiteral("电机 %1 无响应").arg(id));
            continue;
        }

        if (status.activeProtocol == target)
        {
            status.resultText = QStringLiteral("已是目标活动协议，无需切换");
            status.pendingText.clear();
            ++skippedCount;
            motorStatus_.insert(id, status);
            emitMotorStatus(status);
            emit progressChanged(index + 1, ids.size(), QStringLiteral("电机 %1 已是目标协议").arg(id));
            continue;
        }

        QString uid;
        QString error;
        if (issueSwitchCommand(status, target, &uid, &error))
        {
            status.storedProtocol = static_cast<int>(target);
            status.pendingText = QStringLiteral("已写入，必须断电重启");
            status.resultText = QStringLiteral("切换命令已确认");
            status.uid = uid;
            ++successCount;
        }
        else
        {
            status.resultText = QStringLiteral("切换失败：%1").arg(error);
            ++failedCount;
        }

        motorStatus_.insert(id, status);
        emitMotorStatus(status);
        emit progressChanged(index + 1, ids.size(), QStringLiteral("已处理电机 %1").arg(id));
    }

    const QString summary = QStringLiteral("批量写入完成。成功 %1，跳过 %2，失败 %3。成功项需将电机电源完全断电后重新上电，再执行扫描验证。")
                                .arg(successCount)
                                .arg(skippedCount)
                                .arg(failedCount);
    emit logMessage(summary);
    emit operationFinished(summary);
    setBusy(false);
}

void CanWorker::setMotorMechanicalZero(const int motorId)
{
    if (busy_)
    {
        return;
    }
    if (!adapter_.isOpen())
    {
        emit operationFinished(QStringLiteral("请先打开 CAN。"));
        return;
    }
    if (motorId < 1 || motorId > 18)
    {
        emit operationFinished(QStringLiteral("无效的电机 ID。只允许 1 至 18。"));
        return;
    }

    setBusy(true);
    emit progressChanged(0, 1, QStringLiteral("准备设置电机 %1 机械零位").arg(motorId));
    emit logMessage(QStringLiteral("开始设置单个电机机械零位。目标电机 ID=%1。")
                        .arg(motorId));

    MotorProtocolStatus status = probeMotor(motorId, true);
    motorStatus_.insert(motorId, status);
    emitMotorStatus(status);

    auto finishFailure = [this, motorId, &status](const QString& reason)
    {
        status.resultText = QStringLiteral("机械零位设置失败：%1").arg(reason);
        status.pendingText.clear();
        motorStatus_.insert(motorId, status);
        emitMotorStatus(status);
        emit progressChanged(1, 1, QStringLiteral("电机 %1 置零失败").arg(motorId));
        emit logMessage(status.resultText);
        emit operationFinished(status.resultText);
        setBusy(false);
    };

    if (!status.online ||
        (status.activeProtocol != RS03ProtocolType::Private &&
         status.activeProtocol != RS03ProtocolType::Mit))
    {
        finishFailure(QStringLiteral("未识别到私有协议或 MIT 协议应答"));
        return;
    }

    QString zeroError;

    if (status.activeProtocol == RS03ProtocolType::Private)
    {
        QString stopError;
        if (!stopMotorForParameterAccess(status, &stopError))
        {
            finishFailure(QStringLiteral("私有协议停止确认失败：%1").arg(stopError));
            return;
        }

        if (!issuePrivateSetMechanicalZeroCommand(status, &zeroError))
        {
            finishFailure(zeroError);
            return;
        }
    }
    else
    {
        const int logical = status.logicalChannel;

        auto sendMitFrame = [this, logical](
                                const VCI_CAN_OBJ& frame,
                                const QString& purpose,
                                QString* error) -> bool
        {
            if (!transmitWithLog(logical, frame, purpose))
            {
                if (error != nullptr)
                {
                    *error = QStringLiteral("%1发送失败").arg(purpose);
                }
                return false;
            }
            return true;
        };

        auto sendBestEffort = [this, &sendMitFrame](
                                  const VCI_CAN_OBJ& frame,
                                  const QString& purpose)
        {
            QString ignoredError;
            if (!sendMitFrame(frame, purpose, &ignoredError))
            {
                emit logMessage(QStringLiteral("警告：%1。请保持电机失能并检查运行模式。")
                                    .arg(ignoredError));
            }
        };

        const VCI_CAN_OBJ disableFrame =
            RS03Protocol::makeMitStopFrame(motorId);
        const VCI_CAN_OBJ mitModeFrame =
            RS03Protocol::makeMitSetRunModeFrame(
                motorId,
                RS03MitRunMode::Mit);
        const VCI_CAN_OBJ zeroFrame =
            RS03Protocol::makeMitSetMechanicalZeroFrame(motorId);
        const VCI_CAN_OBJ positionModeFrame =
            RS03Protocol::makeMitSetRunModeFrame(
                motorId,
                RS03MitRunMode::Position);

        QString stepError;
        if (!sendMitFrame(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零步骤1/7：首次失能").arg(motorId),
                &stepError))
        {
            finishFailure(stepError);
            return;
        }
        QThread::msleep(10);

        if (!sendMitFrame(
                mitModeFrame,
                QStringLiteral("电机 %1 MIT 置零步骤2/7：切换到运控模式")
                    .arg(motorId),
                &stepError))
        {
            sendBestEffort(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零异常处理：再次失能").arg(motorId));
            finishFailure(stepError);
            return;
        }
        QThread::msleep(10);

        // SetAllJointMotorControlMode(..., restore_enable=false) 在模式切换后
        // 会再次发送失能帧。单电机工具保留这一安全步骤。
        if (!sendMitFrame(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零步骤3/7：运控模式下再次失能")
                    .arg(motorId),
                &stepError))
        {
            finishFailure(stepError);
            return;
        }
        QThread::msleep(10);

        if (!sendMitFrame(
                zeroFrame,
                QStringLiteral("电机 %1 MIT 置零步骤4/7：写入当前机械零位")
                    .arg(motorId),
                &stepError))
        {
            sendBestEffort(
                positionModeFrame,
                QStringLiteral("电机 %1 MIT 置零异常处理：切回伺服位控")
                    .arg(motorId));
            QThread::msleep(10);
            sendBestEffort(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零异常处理：最终失能").arg(motorId));
            finishFailure(stepError);
            return;
        }

        // 与 robot_main 中 ExecuteAllJointMotorsZero 保持一致，
        // 给电机足够时间完成机械零位写入。
        QThread::msleep(100);

        // 切回伺服位控前，SetAllJointMotorControlMode 会先失能。
        if (!sendMitFrame(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零步骤5/7：切回位控前失能")
                    .arg(motorId),
                &stepError))
        {
            sendBestEffort(
                positionModeFrame,
                QStringLiteral("电机 %1 MIT 置零异常处理：尝试切回伺服位控")
                    .arg(motorId));
            QThread::msleep(10);
            sendBestEffort(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零异常处理：最终失能").arg(motorId));
            finishFailure(QStringLiteral(
                "机械零位命令已经发送，但切回伺服位控前的失能帧发送失败：%1")
                              .arg(stepError));
            return;
        }
        QThread::msleep(10);

        if (!sendMitFrame(
                positionModeFrame,
                QStringLiteral("电机 %1 MIT 置零步骤6/7：切回伺服位控")
                    .arg(motorId),
                &stepError))
        {
            sendBestEffort(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零异常处理：最终失能").arg(motorId));
            finishFailure(QStringLiteral(
                "机械零位命令已经发送，但切回伺服位控失败：%1。请保持电机失能并手动检查模式。")
                              .arg(stepError));
            return;
        }
        QThread::msleep(10);

        if (!sendMitFrame(
                disableFrame,
                QStringLiteral("电机 %1 MIT 置零步骤7/7：伺服位控下最终失能")
                    .arg(motorId),
                &stepError))
        {
            finishFailure(QStringLiteral(
                "机械零位命令和伺服位控切换已经发送，但最终失能帧发送失败：%1")
                              .arg(stepError));
            return;
        }
        QThread::msleep(10);

        emit logMessage(QStringLiteral(
            "电机 %1 已按 robot_main 的实际内部顺序完成 MIT 置零帧发送："
            "首次失能 -> MIT运控 -> 再次失能 -> 写零位 -> "
            "切回位控前失能 -> 伺服位控 -> 最终失能。")
                            .arg(motorId));
    }

    QString verificationText;
    const RS03ParameterDefinition* mechPosDefinition = RS03Parameter::find(status.motorModel, 0x7019);
    if (mechPosDefinition != nullptr)
    {
        QString mechPosValue;
        QString rawHex;
        QByteArray rawPayload;
        QString readError;
        if (readSingleParameter(
                status,
                *mechPosDefinition,
                &mechPosValue,
                &rawHex,
                &rawPayload,
                &readError))
        {
            verificationText = QStringLiteral("，mechPos 回读=%1 rad")
                                   .arg(mechPosValue);
        }
        else
        {
            verificationText = QStringLiteral(
                "，置零帧已完成，但 mechPos 辅助回读失败：%1")
                                   .arg(readError);
        }
    }

    status.online = true;
    status.detectionMethod = status.activeProtocol == RS03ProtocolType::Mit
        ? QStringLiteral("单电机置零，复用 robot_main MIT 特殊帧顺序")
        : QStringLiteral("单电机置零，私有协议通信类型6");
    status.pendingText.clear();
    status.resultText = QStringLiteral("机械零位设置流程完成%1")
                            .arg(verificationText);
    motorStatus_.insert(motorId, status);
    emitMotorStatus(status);
    emit progressChanged(1, 1, QStringLiteral("电机 %1 机械零位设置完成").arg(motorId));
    emit logMessage(status.resultText);
    emit operationFinished(status.resultText);
    setBusy(false);
}

QList<uint16_t> CanWorker::parseParameterIndexes(const QString& text) const
{
    QList<uint16_t> indexes;
    QSet<uint16_t> unique;
    const QStringList tokens = text.split(
        QRegularExpression(QStringLiteral("[,;\\s]+")),
        Qt::SkipEmptyParts);

    for (const QString& token : tokens)
    {
        bool ok = false;
        const uint value = token.trimmed().toUInt(&ok, 0);
        if (ok && value <= 0xFFFFu && !unique.contains(static_cast<uint16_t>(value)))
        {
            const uint16_t index = static_cast<uint16_t>(value);
            unique.insert(index);
            indexes.push_back(index);
        }
    }
    return indexes;
}

bool CanWorker::prepareParameterSession(
    const int motorId,
    MotorProtocolStatus* status,
    QString* error)
{
    if (status == nullptr)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("内部错误：状态输出为空。");
        }
        return false;
    }

    if (!adapter_.isOpen())
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("请先打开 CAN。");
        }
        return false;
    }

    const int logicalChannel = config_.logicalChannelForMotor(motorId);
    if (logicalChannel < 0)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("配置中找不到电机 %1 对应的逻辑 CAN 通道。").arg(motorId);
        }
        return false;
    }

    // 参数窗口同时支持私有协议和 MIT 协议。每次操作前重新探测当前实际生效协议。
    MotorProtocolStatus detected = probeMotor(motorId, true);
    if (!detected.online ||
        (detected.activeProtocol != RS03ProtocolType::Private &&
         detected.activeProtocol != RS03ProtocolType::Mit))
    {
        detected.online = false;
        detected.resultText = QStringLiteral("参数事务协议探测失败");
        motorStatus_.insert(motorId, detected);
        emitMotorStatus(detected);

        if (error != nullptr)
        {
            *error = QStringLiteral("电机 %1 未能识别为私有协议或 MIT 协议，参数事务已终止。")
                         .arg(motorId);
        }
        return false;
    }

    QString stopError;
    if (!stopMotorForParameterAccess(detected, &stopError))
    {
        detected.online = false;
        detected.resultText = QStringLiteral("参数事务停止确认失败");
        motorStatus_.insert(motorId, detected);
        emitMotorStatus(detected);

        if (error != nullptr)
        {
            *error = QStringLiteral("电机 %1 当前协议为 %2，但未通过停止帧确认：%3")
                         .arg(motorId)
                         .arg(RS03Protocol::protocolName(detected.activeProtocol))
                         .arg(stopError);
        }
        return false;
    }

    detected.online = true;
    detected.detectionMethod = QStringLiteral("参数事务协议探测并停止确认");
    detected.resultText = QStringLiteral("在线，%1 参数事务已就绪")
                              .arg(RS03Protocol::protocolName(detected.activeProtocol));
    motorStatus_.insert(motorId, detected);
    emitMotorStatus(detected);
    *status = detected;
    return true;
}

bool CanWorker::stopMotorForParameterAccess(
    const MotorProtocolStatus& status,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Private &&
        status.activeProtocol != RS03ProtocolType::Mit)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("只支持私有协议和 MIT 协议参数访问。");
        }
        return false;
    }

    const int logical = status.logicalChannel;
    const int id = status.motorId;
    const bool privateProtocol = status.activeProtocol == RS03ProtocolType::Private;
    const QString protocolName = RS03Protocol::protocolName(status.activeProtocol);
    const VCI_CAN_OBJ stop = privateProtocol
        ? RS03Protocol::makePrivateStopFrame(id, config_.hostId)
        : RS03Protocol::makeMitStopFrame(id);

    std::function<bool(const VCI_CAN_OBJ&)> matcher;
    if (privateProtocol)
    {
        matcher = [id, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isPrivateFeedbackReply(frame, id, config_.hostId);
        };
    }
    else
    {
        matcher = [id, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isMitStatusOrFeedbackReply(frame, id, config_.hostId);
        };
    }

    adapter_.drain(logical, 512);

    for (int attempt = 1; attempt <= config_.parameterTransaction.retries; ++attempt)
    {
        const QString context = QStringLiteral("%1 参数事务停止电机 %2，尝试 %3/%4")
                                    .arg(protocolName)
                                    .arg(id)
                                    .arg(attempt)
                                    .arg(config_.parameterTransaction.retries);
        if (!transmitWithLog(logical, stop, context))
        {
            if (attempt < config_.parameterTransaction.retries)
            {
                QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
            }
            continue;
        }

        VCI_CAN_OBJ reply{};
        int observed = 0;
        if (waitForFrameVerbose(
                logical,
                config_.parameterTransaction.stopReplyTimeoutMs,
                matcher,
                &reply,
                context,
                &observed))
        {
            if (config_.parameterTransaction.settleAfterStopMs > 0)
            {
                QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.settleAfterStopMs));
            }

            adapter_.drain(logical, 512);
            emit logMessage(QStringLiteral("电机 %1 %2停止已确认，稳定等待 %3 ms，参数事务可以开始。")
                                .arg(id)
                                .arg(protocolName)
                                .arg(config_.parameterTransaction.settleAfterStopMs));
            return true;
        }

        if (attempt < config_.parameterTransaction.retries)
        {
            QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
        }
    }

    if (error != nullptr)
    {
        if (privateProtocol)
        {
            *error = QStringLiteral("在 %1 次尝试内未收到私有协议通信类型2停止应答。")
                         .arg(config_.parameterTransaction.retries);
        }
        else
        {
            *error = QStringLiteral("在 %1 次尝试内未收到 MIT 停止状态应答。应答应为标准帧 ID=0x%2，Byte0=0x%3。")
                         .arg(config_.parameterTransaction.retries)
                         .arg(config_.hostId, 3, 16, QLatin1Char('0'))
                         .arg(id, 2, 16, QLatin1Char('0'))
                         .toUpper();
        }
    }
    return false;
}

bool CanWorker::enterMitParameterWriteMode(
    const MotorProtocolStatus& status,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Mit)
    {
        return true;
    }

    const int motorId = status.motorId;
    const VCI_CAN_OBJ modeFrame = RS03Protocol::makeMitSetRunModeFrame(
        motorId, RS03MitRunMode::Mit);
    if (!transmitWithLog(
            status.logicalChannel,
            modeFrame,
            QStringLiteral("电机 %1 MIT 参数写入：临时切换到运控模式").arg(motorId)))
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("切换到 MIT 运控模式的特殊帧发送失败。");
        }
        return false;
    }
    QThread::msleep(10);

    QString stopError;
    if (!stopMotorForParameterAccess(status, &stopError))
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("切到 MIT 运控模式后再次失能失败：%1").arg(stopError);
        }
        return false;
    }
    emit logMessage(QStringLiteral("电机 %1 已临时进入 MIT 运控模式并保持失能，可执行指令15写参数。")
                        .arg(motorId));
    return true;
}

bool CanWorker::restoreMitServoPositionMode(
    const MotorProtocolStatus& status,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Mit)
    {
        return true;
    }

    const int motorId = status.motorId;
    QString stopError;
    bool ok = stopMotorForParameterAccess(status, &stopError);
    if (!ok)
    {
        emit logMessage(QStringLiteral("警告：电机 %1 切回伺服位控前失能确认失败：%2")
                            .arg(motorId).arg(stopError));
    }

    const VCI_CAN_OBJ positionFrame = RS03Protocol::makeMitSetRunModeFrame(
        motorId, RS03MitRunMode::Position);
    if (!transmitWithLog(
            status.logicalChannel,
            positionFrame,
            QStringLiteral("电机 %1 MIT 参数写入：恢复伺服位置模式").arg(motorId)))
    {
        ok = false;
        if (error != nullptr)
        {
            *error = QStringLiteral("恢复伺服位置模式的特殊帧发送失败；请保持电机失能并人工检查。");
        }
    }
    QThread::msleep(10);

    QString finalStopError;
    if (!stopMotorForParameterAccess(status, &finalStopError))
    {
        ok = false;
        if (error != nullptr)
        {
            *error = QStringLiteral("恢复伺服位置模式后最终失能确认失败：%1").arg(finalStopError);
        }
    }
    if (ok)
    {
        emit logMessage(QStringLiteral("电机 %1 已恢复伺服位置模式并保持失能。")
                            .arg(motorId));
    }
    return ok;
}

bool CanWorker::readSingleParameter(
    const MotorProtocolStatus& status,
    const RS03ParameterDefinition& definition,
    QString* value,
    QString* rawHex,
    QByteArray* rawPayload,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Private &&
        status.activeProtocol != RS03ProtocolType::Mit)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("参数读取只支持私有协议和 MIT 协议。");
        }
        return false;
    }

    const int logical = status.logicalChannel;
    const int id = status.motorId;
    const bool privateProtocol = status.activeProtocol == RS03ProtocolType::Private;
    const QString protocolName = RS03Protocol::protocolName(status.activeProtocol);
    const VCI_CAN_OBJ query = privateProtocol
        ? RS03Protocol::makePrivateReadParameterFrame(id, config_.hostId, definition.index)
        : RS03Protocol::makeMitReadParameterFrame(id, definition.index);

    adapter_.drain(logical, 512);

    BYTE payload[4]{};
    int privateResponseStatus = -1;
    std::function<bool(const VCI_CAN_OBJ&)> matcher;
    if (privateProtocol)
    {
        matcher = [&status, &definition, &payload, &privateResponseStatus, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::decodePrivateReadParameterReply(
                frame,
                status.motorId,
                config_.hostId,
                definition.index,
                payload,
                &privateResponseStatus);
        };
    }
    else
    {
        matcher = [&status, &definition, &payload, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::decodeMitReadParameterReply(
                frame,
                status.motorId,
                config_.hostId,
                definition.index,
                payload);
        };
    }

    auto finishDecoded = [&]() -> bool
    {
        if (privateProtocol && privateResponseStatus != 0)
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("私有协议通信类型17返回读取失败状态 0x%1。")
                             .arg(privateResponseStatus, 2, 16, QLatin1Char('0'))
                             .toUpper();
            }
            return false;
        }
        if (value != nullptr)
        {
            *value = RS03Parameter::decodeValue(definition, payload, 4);
        }
        if (rawHex != nullptr)
        {
            *rawHex = RS03Parameter::payloadHex(payload, 4);
        }
        if (rawPayload != nullptr)
        {
            *rawPayload = QByteArray(reinterpret_cast<const char*>(payload), 4);
        }
        return true;
    };

    for (int attempt = 1; attempt <= config_.parameterTransaction.retries; ++attempt)
    {
        const QString context = QStringLiteral("读取电机 %1 %2参数 %3 %4，尝试 %5/%6")
                                    .arg(id)
                                    .arg(protocolName)
                                    .arg(RS03Parameter::indexText(definition.index))
                                    .arg(definition.name)
                                    .arg(attempt)
                                    .arg(config_.parameterTransaction.retries);

        if (!transmitWithLog(logical, query, context))
        {
            if (attempt < config_.parameterTransaction.retries)
            {
                QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
            }
            continue;
        }

        VCI_CAN_OBJ reply{};
        int observed = 0;
        if (waitForFrameVerbose(
                logical,
                config_.parameterTransaction.parameterReplyTimeoutMs,
                matcher,
                &reply,
                context,
                &observed))
        {
            emit logMessage(QStringLiteral("电机 %1 %2参数 %3 读取应答已确认，ID=0x%4。")
                                .arg(id)
                                .arg(protocolName)
                                .arg(RS03Parameter::indexText(definition.index))
                                .arg(reply.ID, reply.ExternFlag ? 8 : 3, 16, QLatin1Char('0'))
                                .toUpper());
            return finishDecoded();
        }

        if (attempt < config_.parameterTransaction.retries)
        {
            QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
        }
    }

    VCI_CAN_OBJ lateReply{};
    int lateObserved = 0;
    const int graceTimeout = std::max(50, config_.parameterTransaction.parameterReplyTimeoutMs / 2);
    const QString graceContext = QStringLiteral("读取电机 %1 %2参数 %3 的迟到应答宽限")
                                     .arg(id)
                                     .arg(protocolName)
                                     .arg(RS03Parameter::indexText(definition.index));
    if (waitForFrameVerbose(
            logical,
            graceTimeout,
            matcher,
            &lateReply,
            graceContext,
            &lateObserved))
    {
        emit logMessage(QStringLiteral("电机 %1 %2参数 %3 收到迟到应答。")
                            .arg(id)
                            .arg(protocolName)
                            .arg(RS03Parameter::indexText(definition.index)));
        return finishDecoded();
    }

    if (error != nullptr)
    {
        if (privateProtocol)
        {
            *error = QStringLiteral(
                         "未收到私有协议通信类型17应答。请求扩展帧 ID=0x%1，索引字节=%2 %3。")
                         .arg(query.ID, 8, 16, QLatin1Char('0'))
                         .arg(definition.index & 0xFFu, 2, 16, QLatin1Char('0'))
                         .arg((definition.index >> 8) & 0xFFu, 2, 16, QLatin1Char('0'))
                         .toUpper();
        }
        else
        {
            *error = QStringLiteral(
                         "未收到 MIT 指令14应答。请求标准帧 ID=0x%1，索引字节=%2 %3。程序接受主机 ID=0x%4 的实机应答，也兼容模式3应答。")
                         .arg(query.ID, 3, 16, QLatin1Char('0'))
                         .arg(definition.index & 0xFFu, 2, 16, QLatin1Char('0'))
                         .arg((definition.index >> 8) & 0xFFu, 2, 16, QLatin1Char('0'))
                         .arg(config_.hostId, 3, 16, QLatin1Char('0'))
                         .toUpper();
        }
    }
    return false;
}

bool CanWorker::writeSingleParameter(
    const MotorProtocolStatus& status,
    const RS03ParameterDefinition& definition,
    const QByteArray& payload,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Private &&
        status.activeProtocol != RS03ProtocolType::Mit)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("参数写入只支持私有协议和 MIT 协议。");
        }
        return false;
    }

    const int logical = status.logicalChannel;
    const int id = status.motorId;
    const bool privateProtocol = status.activeProtocol == RS03ProtocolType::Private;
    const QString protocolName = RS03Protocol::protocolName(status.activeProtocol);
    const VCI_CAN_OBJ command = privateProtocol
        ? RS03Protocol::makePrivateWriteParameterFrame(id, config_.hostId, definition.index, payload)
        : RS03Protocol::makeMitWriteParameterFrame(id, definition.index, payload);

    std::function<bool(const VCI_CAN_OBJ&)> matcher;
    if (privateProtocol)
    {
        // 手册规定私有协议通信类型18应答为通信类型2电机反馈帧。
        matcher = [id, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isPrivateFeedbackReply(frame, id, config_.hostId);
        };
    }
    else
    {
        matcher = [id, &definition, &payload, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isMitWriteParameterAck(
                frame,
                id,
                config_.hostId,
                definition.index,
                payload);
        };
    }

    adapter_.drain(logical, 512);

    for (int attempt = 1; attempt <= config_.parameterTransaction.retries; ++attempt)
    {
        const QString context = QStringLiteral("写入电机 %1 %2参数 %3 %4，尝试 %5/%6")
                                    .arg(id)
                                    .arg(protocolName)
                                    .arg(RS03Parameter::indexText(definition.index))
                                    .arg(definition.name)
                                    .arg(attempt)
                                    .arg(config_.parameterTransaction.retries);

        if (!transmitWithLog(logical, command, context))
        {
            if (attempt < config_.parameterTransaction.retries)
            {
                QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
            }
            continue;
        }

        VCI_CAN_OBJ reply{};
        int observed = 0;
        if (waitForFrameVerbose(
                logical,
                config_.parameterTransaction.parameterReplyTimeoutMs,
                matcher,
                &reply,
                context,
                &observed))
        {
            emit logMessage(QStringLiteral("电机 %1 %2参数 %3 写入应答已确认，ID=0x%4。")
                                .arg(id)
                                .arg(protocolName)
                                .arg(RS03Parameter::indexText(definition.index))
                                .arg(reply.ID, reply.ExternFlag ? 8 : 3, 16, QLatin1Char('0'))
                                .toUpper());
            return true;
        }

        if (attempt < config_.parameterTransaction.retries)
        {
            QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
        }
    }

    VCI_CAN_OBJ lateReply{};
    int lateObserved = 0;
    const int graceTimeout = std::max(50, config_.parameterTransaction.parameterReplyTimeoutMs / 2);
    const QString graceContext = QStringLiteral("写入电机 %1 %2参数 %3 的迟到应答宽限")
                                     .arg(id)
                                     .arg(protocolName)
                                     .arg(RS03Parameter::indexText(definition.index));
    if (waitForFrameVerbose(
            logical,
            graceTimeout,
            matcher,
            &lateReply,
            graceContext,
            &lateObserved))
    {
        emit logMessage(QStringLiteral("电机 %1 %2参数 %3 收到迟到写入应答。")
                            .arg(id)
                            .arg(protocolName)
                            .arg(RS03Parameter::indexText(definition.index)));
        return true;
    }

    if (error != nullptr)
    {
        if (privateProtocol)
        {
            *error = QStringLiteral(
                         "未收到私有协议通信类型18对应的通信类型2反馈。请求扩展帧 ID=0x%1，索引=%2。")
                         .arg(command.ID, 8, 16, QLatin1Char('0'))
                         .arg(RS03Parameter::indexText(definition.index))
                         .toUpper();
        }
        else
        {
            *error = QStringLiteral(
                         "未收到 MIT 指令15应答。请求标准帧 ID=0x%1，索引=%2。程序接受主机 ID=0x%3 的实机回显，也兼容模式4应答。")
                         .arg(command.ID, 3, 16, QLatin1Char('0'))
                         .arg(RS03Parameter::indexText(definition.index))
                         .arg(config_.hostId, 3, 16, QLatin1Char('0'))
                         .toUpper();
        }
    }
    return false;
}

bool CanWorker::verifyParameterPayload(
    const MotorProtocolStatus& status,
    const RS03ParameterDefinition& definition,
    const QByteArray& expectedPayload,
    QString* readValue,
    QString* error)
{
    QString value;
    QString rawHex;
    QByteArray actualPayload;
    QString readError;
    if (!readSingleParameter(
            status,
            definition,
            &value,
            &rawHex,
            &actualPayload,
            &readError))
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("写入后回读失败：%1").arg(readError);
        }
        return false;
    }

    const int size = RS03Parameter::payloadSize(definition.type);
    if (size <= 0 || expectedPayload.left(size) != actualPayload.left(size))
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("写入后回读值不一致。期望原始字节 %1，实际 %2。")
                         .arg(RS03Parameter::payloadHex(
                                  reinterpret_cast<const BYTE*>(expectedPayload.constData()),
                                  expectedPayload.size()))
                         .arg(rawHex);
        }
        return false;
    }

    if (readValue != nullptr)
    {
        *readValue = value;
    }
    return true;
}

bool CanWorker::writeParameterAndVerify(
    const MotorProtocolStatus& status,
    const RS03ParameterDefinition& definition,
    const QByteArray& payload,
    QString* verifiedValue,
    bool* acknowledged,
    QString* error)
{
    QString writeError;
    const bool ack = writeSingleParameter(status, definition, payload, &writeError);
    if (acknowledged != nullptr)
    {
        *acknowledged = ack;
    }

    if (!definition.readable())
    {
        if (!ack && error != nullptr)
        {
            *error = writeError;
        }
        return ack;
    }

    QThread::msleep(static_cast<unsigned long>(
        std::max(20, config_.parameterTransaction.retryGapMs)));
    QString verifyError;
    if (verifyParameterPayload(
            status, definition, payload, verifiedValue, &verifyError))
    {
        if (!ack)
        {
            emit logMessage(
                QStringLiteral("电机 %1 参数 %2 未收到写入应答，但指令14回读与目标原始字节一致，按写入成功处理。")
                    .arg(status.motorId)
                    .arg(RS03Parameter::indexText(definition.index)));
        }
        return true;
    }

    if (error != nullptr)
    {
        *error = ack
            ? QStringLiteral("写入应答已收到，但%1").arg(verifyError)
            : QStringLiteral("%1；随后%2").arg(writeError, verifyError);
    }
    return false;
}

bool CanWorker::saveParametersInternal(
    const MotorProtocolStatus& status,
    QString* uid,
    QString* error)
{
    if (status.activeProtocol != RS03ProtocolType::Private &&
        status.activeProtocol != RS03ProtocolType::Mit)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("参数保存只支持私有协议和 MIT 协议。");
        }
        return false;
    }

    const int logical = status.logicalChannel;
    const int id = status.motorId;
    const bool privateProtocol = status.activeProtocol == RS03ProtocolType::Private;
    const QString protocolName = RS03Protocol::protocolName(status.activeProtocol);
    const VCI_CAN_OBJ command = privateProtocol
        ? RS03Protocol::makePrivateSaveParametersFrame(id, config_.hostId)
        : RS03Protocol::makeMitSaveParametersFrame(id);

    std::function<bool(const VCI_CAN_OBJ&)> matcher;
    if (privateProtocol)
    {
        matcher = [id, this](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isPrivateFeedbackReply(frame, id, config_.hostId);
        };
    }
    else
    {
        matcher = [id, &command](const VCI_CAN_OBJ& frame)
        {
            return RS03Protocol::isMitUidAck(frame, id, command);
        };
    }

    adapter_.drain(logical, 512);

    for (int attempt = 1; attempt <= config_.parameterTransaction.retries; ++attempt)
    {
        const QString context = QStringLiteral("保存电机 %1 %2可存储参数，尝试 %3/%4")
                                    .arg(id)
                                    .arg(protocolName)
                                    .arg(attempt)
                                    .arg(config_.parameterTransaction.retries);
        if (!transmitWithLog(logical, command, context))
        {
            if (attempt < config_.parameterTransaction.retries)
            {
                QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
            }
            continue;
        }

        VCI_CAN_OBJ reply{};
        int observed = 0;
        if (waitForFrameVerbose(
                logical,
                std::max(300, config_.parameterTransaction.parameterReplyTimeoutMs),
                matcher,
                &reply,
                context,
                &observed))
        {
            if (uid != nullptr)
            {
                *uid = privateProtocol ? QString() : RS03Protocol::uidToHex(reply);
            }
            return true;
        }

        if (attempt < config_.parameterTransaction.retries)
        {
            QThread::msleep(static_cast<unsigned long>(config_.parameterTransaction.retryGapMs));
        }
    }

    if (error != nullptr)
    {
        *error = privateProtocol
            ? QStringLiteral("未收到私有协议通信类型22对应的通信类型2保存应答。")
            : QStringLiteral("未收到 MIT 指令12保存应答。等待期间的未匹配帧已写入运行日志。");
    }
    return false;
}

void CanWorker::readMotorParameters(
    const int motorId,
    const QString& commaSeparatedIndexes)
{
    if (busy_)
    {
        emit parameterSessionFinished(motorId, QStringLiteral("当前已有CAN操作正在执行。"));
        return;
    }

    const QList<uint16_t> indexes = parseParameterIndexes(commaSeparatedIndexes);
    if (indexes.isEmpty())
    {
        emit parameterSessionFinished(motorId, QStringLiteral("没有有效的参数索引。"));
        return;
    }

    setBusy(true);
    MotorProtocolStatus status;
    QString prepareError;
    if (!prepareParameterSession(motorId, &status, &prepareError))
    {
        emit parameterSessionFinished(motorId, prepareError);
        emit logMessage(prepareError);
        setBusy(false);
        return;
    }

    const QString protocol = RS03Protocol::protocolName(status.activeProtocol);
    emit parameterSessionStarted(
        motorId,
        protocol,
        indexes.size(),
        QStringLiteral("电机已停止，开始使用 %1 读取公开的0x70xx单参数。")
            .arg(status.activeProtocol == RS03ProtocolType::Private
                     ? QStringLiteral("私有协议通信类型17")
                     : QStringLiteral("MIT 指令14")));

    int success = 0;
    int failed = 0;
    int consecutiveCommunicationFailures = 0;
    constexpr int kAbortAfterConsecutiveFailures = 3;

    for (int i = 0; i < indexes.size(); ++i)
    {
        const uint16_t index = indexes.at(i);
        const RS03ParameterDefinition* definition = RS03Parameter::find(status.motorModel, index);
        emit progressChanged(
            i,
            indexes.size(),
            QStringLiteral("读取电机 %1 参数 %2")
                .arg(motorId)
                .arg(RS03Parameter::indexText(index)));

        if (definition == nullptr)
        {
            const QString message = QStringLiteral("参数索引不在说明书公开的0x7005至0x702E单参数列表中。" );
            emit parameterReadResult(motorId, index, false, QString(), QString(), message);
            ++failed;
            continue;
        }

        if (!definition->readable())
        {
            const QString message = QStringLiteral("该参数在手册中标记为仅写，未发送读取指令。");
            emit parameterReadResult(motorId, index, false, QString(), QString(), message);
            ++failed;
            continue;
        }

        QString value;
        QString rawHex;
        QByteArray payload;
        QString error;
        const bool ok = readSingleParameter(
            status,
            *definition,
            &value,
            &rawHex,
            &payload,
            &error);

        if (ok)
        {
            const QString message = QStringLiteral("读取成功");
            emit parameterReadResult(motorId, index, true, value, rawHex, message);
            ++success;
            consecutiveCommunicationFailures = 0;
        }
        else
        {
            emit parameterReadResult(motorId, index, false, QString(), QString(), error);
            ++failed;
            ++consecutiveCommunicationFailures;
        }

        emit progressChanged(
            i + 1,
            indexes.size(),
            QStringLiteral("已处理参数 %1").arg(RS03Parameter::indexText(index)));

        if (consecutiveCommunicationFailures >= kAbortAfterConsecutiveFailures)
        {
            const QString abortMessage = QStringLiteral(
                "连续 %1 个可读参数未收到当前协议的参数读取应答，已停止继续发送，避免重复占用 CAN 总线。请检查运行日志中的未匹配帧。")
                                             .arg(kAbortAfterConsecutiveFailures);
            emit logMessage(abortMessage);

            for (int remaining = i + 1; remaining < indexes.size(); ++remaining)
            {
                const uint16_t remainingIndex = indexes.at(remaining);
                emit parameterReadResult(
                    motorId,
                    remainingIndex,
                    false,
                    QString(),
                    QString(),
                    abortMessage);
                ++failed;
            }
            break;
        }
    }

    const QString summary = QStringLiteral("电机 %1 参数读取完成。成功 %2，失败 %3。")
                                .arg(motorId)
                                .arg(success)
                                .arg(failed);
    emit parameterSessionFinished(motorId, summary);
    emit logMessage(summary);
    setBusy(false);
}

void CanWorker::writeMotorParameter(
    const int motorId,
    const int parameterIndex,
    const QString& valueText,
    const bool saveAfterWrite)
{
    if (busy_)
    {
        emit parameterWriteResult(
            motorId,
            parameterIndex,
            false,
            QString(),
            QStringLiteral("当前已有CAN操作正在执行。"));
        return;
    }

    if (parameterIndex < 0 || parameterIndex > 0xFFFF)
    {
        emit parameterWriteResult(
            motorId,
            parameterIndex,
            false,
            QString(),
            QStringLiteral("参数索引无效。"));
        return;
    }

    const MotorModel configuredModel = config_.motorModelForMotor(motorId);
    const RS03ParameterDefinition* definition =
        RS03Parameter::find(configuredModel, static_cast<uint16_t>(parameterIndex));
    if (definition == nullptr)
    {
        emit parameterWriteResult(
            motorId,
            parameterIndex,
            false,
            QString(),
            QStringLiteral("参数不在说明书公开的0x7005至0x702E单参数列表中。"));
        return;
    }

    QByteArray payload;
    QString normalized;
    QString encodeError;
    if (!RS03Parameter::encodeValue(
            *definition,
            valueText,
            &payload,
            &normalized,
            &encodeError))
    {
        emit parameterWriteResult(
            motorId,
            parameterIndex,
            false,
            QString(),
            encodeError);
        return;
    }

    setBusy(true);
    MotorProtocolStatus status;
    QString prepareError;
    if (!prepareParameterSession(motorId, &status, &prepareError))
    {
        emit parameterWriteResult(
            motorId,
            parameterIndex,
            false,
            QString(),
            prepareError);
        emit parameterSessionFinished(motorId, prepareError);
        setBusy(false);
        return;
    }

    emit parameterSessionStarted(
        motorId,
        RS03Protocol::protocolName(status.activeProtocol),
        1,
        QStringLiteral("电机已停止，准备写入参数 %1 %2。")
            .arg(RS03Parameter::indexText(definition->index))
            .arg(definition->name));

    QString verifiedValue = normalized;
    QByteArray currentPayload;
    bool alreadyMatches = false;
    if (definition->readable())
    {
        QString currentValue;
        QString rawHex;
        QString readError;
        if (readSingleParameter(
                status, *definition, &currentValue, &rawHex, &currentPayload, &readError))
        {
            const int size = RS03Parameter::payloadSize(definition->type);
            alreadyMatches = currentPayload.left(size) == payload.left(size);
            verifiedValue = currentValue;
        }
    }

    bool ok = true;
    bool acknowledged = false;
    QString failure;
    bool mitWriteModeRequested = false;
    if (!alreadyMatches)
    {
        if (status.activeProtocol == RS03ProtocolType::Mit)
        {
            mitWriteModeRequested = true;
            ok = enterMitParameterWriteMode(status, &failure);
        }
        if (ok)
        {
            ok = writeParameterAndVerify(
                status, *definition, payload, &verifiedValue, &acknowledged, &failure);
        }
    }
    else
    {
        emit logMessage(QStringLiteral("电机 %1 参数 %2 当前值已与目标原始字节一致，跳过写入。")
                            .arg(motorId)
                            .arg(RS03Parameter::indexText(definition->index)));
    }

    QString saveMessage;
    if (ok && saveAfterWrite)
    {
        QString uid;
        QString saveError;
        if (!saveParametersInternal(status, &uid, &saveError))
        {
            ok = false;
            failure = QStringLiteral("参数已验证，但保存失败：%1").arg(saveError);
        }
        else
        {
            saveMessage = QStringLiteral("，并已收到保存命令应答");
        }
    }

    if (mitWriteModeRequested)
    {
        QString restoreError;
        if (!restoreMitServoPositionMode(status, &restoreError))
        {
            ok = false;
            failure = failure.isEmpty()
                ? restoreError
                : QStringLiteral("%1；%2").arg(failure, restoreError);
        }
    }

    QString message;
    if (!ok)
    {
        message = QStringLiteral("参数写入失败：%1").arg(failure);
    }
    else if (alreadyMatches)
    {
        message = QStringLiteral("当前值已经与目标值一致，未重复写入%1。")
                      .arg(saveMessage);
    }
    else if (definition->readable())
    {
        message = QStringLiteral("写入并回读验证成功%1%2。")
                      .arg(acknowledged ? QString() : QStringLiteral("（未收到指令15回显，以指令14回读为准）"))
                      .arg(saveMessage);
    }
    else
    {
        message = QStringLiteral("写入命令已收到应答%1。该参数在手册中标记为仅写，无法回读验证。")
                      .arg(saveMessage);
    }

    emit parameterWriteResult(motorId, parameterIndex, ok, verifiedValue, message);
    emit parameterSessionFinished(motorId, message);
    emit logMessage(QStringLiteral("电机 %1 参数 %2 %3：%4")
                        .arg(motorId)
                        .arg(RS03Parameter::indexText(definition->index))
                        .arg(definition->name)
                        .arg(message));
    setBusy(false);
}

void CanWorker::writeBatchLoopGains(
    const QString& commaSeparatedMotorIds,
    const QString& currentKp,
    const QString& locationKp,
    const QString& speedKp,
    const QString& speedKi,
    const bool saveAfterWrite)
{
    if (busy_)
    {
        emit batchGainFinished(QStringLiteral("当前已有 CAN 操作正在执行。"), commaSeparatedMotorIds);
        return;
    }

    const QList<int> motorIds = parseMotorIds(commaSeparatedMotorIds);
    const RS03ParameterDefinition* validationCurrentDefinition = RS03Parameter::find(MotorModel::RS03, 0x7010);
    const RS03ParameterDefinition* validationLocationDefinition = RS03Parameter::find(MotorModel::RS03, 0x701E);
    const RS03ParameterDefinition* validationSpeedDefinition = RS03Parameter::find(MotorModel::RS03, 0x701F);
    const RS03ParameterDefinition* validationSpeedKiDefinition = RS03Parameter::find(MotorModel::RS03, 0x7020);
    QByteArray currentPayload;
    QByteArray locationPayload;
    QByteArray speedPayload;
    QByteArray speedKiPayload;
    QString normalizedCurrent;
    QString normalizedLocation;
    QString normalizedSpeed;
    QString normalizedSpeedKi;
    QString encodeError;
    if (motorIds.isEmpty() || validationCurrentDefinition == nullptr ||
        validationLocationDefinition == nullptr || validationSpeedDefinition == nullptr ||
        validationSpeedKiDefinition == nullptr)
    {
        emit batchGainFinished(QStringLiteral("没有有效的电机 ID 或环路增益参数定义。"), commaSeparatedMotorIds);
        return;
    }
    if (!RS03Parameter::encodeValue(
            *validationCurrentDefinition, currentKp, &currentPayload, &normalizedCurrent, &encodeError) ||
        !RS03Parameter::encodeValue(
            *validationLocationDefinition, locationKp, &locationPayload, &normalizedLocation, &encodeError) ||
        !RS03Parameter::encodeValue(
            *validationSpeedDefinition, speedKp, &speedPayload, &normalizedSpeed, &encodeError) ||
        !RS03Parameter::encodeValue(
            *validationSpeedKiDefinition, speedKi, &speedKiPayload, &normalizedSpeedKi, &encodeError))
    {
        emit batchGainFinished(QStringLiteral("环路增益输入无效：%1").arg(encodeError), commaSeparatedMotorIds);
        return;
    }

    setBusy(true);
    int successCount = 0;
    QStringList failedIds;

    for (int position = 0; position < motorIds.size(); ++position)
    {
        const int motorId = motorIds.at(position);
        emit progressChanged(
            position,
            motorIds.size(),
            QStringLiteral("批量设置环路增益：电机 %1（%2/%3）")
                .arg(motorId)
                .arg(position + 1)
                .arg(motorIds.size()));

        MotorProtocolStatus status;
        QString error;
        if (!prepareParameterSession(motorId, &status, &error))
        {
            failedIds.push_back(QString::number(motorId));
            emit batchGainMotorResult(motorId, false, error);
            emit logMessage(QStringLiteral("批量环路增益：%1").arg(error));
            continue;
        }

        const RS03ParameterDefinition* currentDefinition = RS03Parameter::find(status.motorModel, 0x7010);
        const RS03ParameterDefinition* locationDefinition = RS03Parameter::find(status.motorModel, 0x701E);
        const RS03ParameterDefinition* speedDefinition = RS03Parameter::find(status.motorModel, 0x701F);
        const RS03ParameterDefinition* speedKiDefinition = RS03Parameter::find(status.motorModel, 0x7020);
        if (currentDefinition == nullptr || locationDefinition == nullptr ||
            speedDefinition == nullptr || speedKiDefinition == nullptr)
        {
            const QString message = QStringLiteral("%1 参数定义不完整，未执行写入。")
                                        .arg(MotorModels::toString(status.motorModel));
            failedIds.push_back(QString::number(motorId));
            emit batchGainMotorResult(motorId, false, message);
            emit logMessage(QStringLiteral("电机 %1：%2").arg(motorId).arg(message));
            continue;
        }

        QString originalCurrentValue;
        QString originalLocationValue;
        QString originalSpeedValue;
        QString originalSpeedKiValue;
        QString rawHex;
        QByteArray originalCurrentPayload;
        QByteArray originalLocationPayload;
        QByteArray originalSpeedPayload;
        QByteArray originalSpeedKiPayload;
        if (!readSingleParameter(
                status, *currentDefinition, &originalCurrentValue, &rawHex,
                &originalCurrentPayload, &error) ||
            !readSingleParameter(
                status, *locationDefinition, &originalLocationValue, &rawHex,
                &originalLocationPayload, &error) ||
            !readSingleParameter(
                status, *speedDefinition, &originalSpeedValue, &rawHex,
                &originalSpeedPayload, &error) ||
            !readSingleParameter(
                status, *speedKiDefinition, &originalSpeedKiValue, &rawHex,
                &originalSpeedKiPayload, &error))
        {
            const QString message = QStringLiteral("读取执行前四项环路增益原值失败：%1；未写入。").arg(error);
            failedIds.push_back(QString::number(motorId));
            emit batchGainMotorResult(motorId, false, message);
            emit logMessage(QStringLiteral("电机 %1：%2").arg(motorId).arg(message));
            continue;
        }

        const int currentSize = RS03Parameter::payloadSize(currentDefinition->type);
        const int locationSize = RS03Parameter::payloadSize(locationDefinition->type);
        const int speedSize = RS03Parameter::payloadSize(speedDefinition->type);
        const int speedKiSize = RS03Parameter::payloadSize(speedKiDefinition->type);
        const bool currentNeedsWrite =
            originalCurrentPayload.left(currentSize) != currentPayload.left(currentSize);
        const bool locationNeedsWrite =
            originalLocationPayload.left(locationSize) != locationPayload.left(locationSize);
        const bool speedNeedsWrite =
            originalSpeedPayload.left(speedSize) != speedPayload.left(speedSize);
        const bool speedKiNeedsWrite =
            originalSpeedKiPayload.left(speedKiSize) != speedKiPayload.left(speedKiSize);

        if (!currentNeedsWrite && !locationNeedsWrite &&
            !speedNeedsWrite && !speedKiNeedsWrite)
        {
            bool saveOk = true;
            if (saveAfterWrite)
            {
                QString uid;
                saveOk = saveParametersInternal(status, &uid, &error);
            }
            const QString message = saveOk
                ? QStringLiteral("四项环路增益已与目标值一致，跳过写入%1。")
                      .arg(saveAfterWrite ? QStringLiteral("并已收到保存应答") : QString())
                : QStringLiteral("四项环路增益已与目标值一致，但保存失败：%1").arg(error);
            if (saveOk)
            {
                ++successCount;
            }
            else
            {
                failedIds.push_back(QString::number(motorId));
            }
            emit batchGainMotorResult(motorId, saveOk, message);
            emit logMessage(QStringLiteral("电机 %1：%2").arg(motorId).arg(message));
            continue;
        }

        bool modeRequested = false;
        bool transactionOk = true;
        bool writeFailed = false;
        QString failure;
        if (status.activeProtocol == RS03ProtocolType::Mit)
        {
            modeRequested = true;
            transactionOk = enterMitParameterWriteMode(status, &failure);
            writeFailed = !transactionOk;
        }

        QString verifiedValue;
        bool acknowledged = false;
        if (transactionOk && currentNeedsWrite)
        {
            transactionOk = writeParameterAndVerify(
                status, *currentDefinition, currentPayload,
                &verifiedValue, &acknowledged, &failure);
            writeFailed = !transactionOk;
        }
        if (transactionOk && locationNeedsWrite)
        {
            transactionOk = writeParameterAndVerify(
                status, *locationDefinition, locationPayload,
                &verifiedValue, &acknowledged, &failure);
            writeFailed = !transactionOk;
        }
        if (transactionOk && speedNeedsWrite)
        {
            transactionOk = writeParameterAndVerify(
                status, *speedDefinition, speedPayload,
                &verifiedValue, &acknowledged, &failure);
            writeFailed = !transactionOk;
        }
        if (transactionOk && speedKiNeedsWrite)
        {
            transactionOk = writeParameterAndVerify(
                status, *speedKiDefinition, speedKiPayload,
                &verifiedValue, &acknowledged, &failure);
            writeFailed = !transactionOk;
        }

        QString rollbackMessage;
        if (writeFailed)
        {
            auto ensureOriginal = [&](const RS03ParameterDefinition& definition,
                                      const QByteArray& originalPayload) -> bool
            {
                QString restoreError;
                if (verifyParameterPayload(
                        status, definition, originalPayload, nullptr, &restoreError))
                {
                    return true;
                }
                bool restoreAck = false;
                return writeParameterAndVerify(
                    status, definition, originalPayload,
                    nullptr, &restoreAck, &restoreError);
            };
            const bool currentRestored = !currentNeedsWrite ||
                ensureOriginal(*currentDefinition, originalCurrentPayload);
            const bool locationRestored = !locationNeedsWrite ||
                ensureOriginal(*locationDefinition, originalLocationPayload);
            const bool speedRestored = !speedNeedsWrite ||
                ensureOriginal(*speedDefinition, originalSpeedPayload);
            const bool speedKiRestored = !speedKiNeedsWrite ||
                ensureOriginal(*speedKiDefinition, originalSpeedKiPayload);
            rollbackMessage = currentRestored && locationRestored &&
                    speedRestored && speedKiRestored
                ? QStringLiteral("已确认四项参数恢复为执行前原值，未保存。")
                : QStringLiteral("未能完整恢复执行前原值，未保存，请人工检查。");
        }

        if (transactionOk && saveAfterWrite)
        {
            QString uid;
            if (!saveParametersInternal(status, &uid, &error))
            {
                transactionOk = false;
                failure = QStringLiteral(
                    "四项环路增益已回读一致，但保存失败：%1。当前 RAM 值已改变，请人工检查。")
                              .arg(error);
            }
        }

        if (modeRequested)
        {
            QString restoreModeError;
            if (!restoreMitServoPositionMode(status, &restoreModeError))
            {
                transactionOk = false;
                failure = failure.isEmpty()
                    ? restoreModeError
                    : QStringLiteral("%1；%2").arg(failure, restoreModeError);
            }
        }

        QString message;
        if (transactionOk)
        {
            message = QStringLiteral("cur_kp=%1，loc_kp=%2，spd_kp=%3，spd_ki=%4，回读验证成功%5。")
                          .arg(normalizedCurrent, normalizedLocation, normalizedSpeed, normalizedSpeedKi,
                               saveAfterWrite ? QStringLiteral("并已收到保存应答")
                                              : QStringLiteral("，未发送保存命令"));
            ++successCount;
        }
        else
        {
            message = QStringLiteral("批量写入失败：%1%2")
                          .arg(failure,
                               rollbackMessage.isEmpty()
                                   ? QString()
                                   : QStringLiteral("；%1").arg(rollbackMessage));
            failedIds.push_back(QString::number(motorId));
        }
        emit batchGainMotorResult(motorId, transactionOk, message);
        emit logMessage(QStringLiteral("电机 %1：%2").arg(motorId).arg(message));
    }

    emit progressChanged(motorIds.size(), motorIds.size(), QStringLiteral("批量环路增益设置完成"));
    const QString summary = QStringLiteral("批量环路增益设置完成：成功 %1，失败 %2，共 %3 台。%4")
                                .arg(successCount)
                                .arg(failedIds.size())
                                .arg(motorIds.size())
                                .arg(failedIds.isEmpty()
                                         ? QString()
                                         : QStringLiteral("失败电机 ID：[%1]。").arg(failedIds.join(QLatin1Char(','))));
    emit logMessage(summary);
    emit batchGainFinished(summary, failedIds.join(QLatin1Char(',')));
    emit operationFinished(summary);
    setBusy(false);
}

void CanWorker::saveMotorParameters(const int motorId)
{
    if (busy_)
    {
        emit parameterSessionFinished(motorId, QStringLiteral("当前已有CAN操作正在执行。"));
        return;
    }

    setBusy(true);
    MotorProtocolStatus status;
    QString prepareError;
    if (!prepareParameterSession(motorId, &status, &prepareError))
    {
        emit parameterSessionFinished(motorId, prepareError);
        setBusy(false);
        return;
    }

    emit parameterSessionStarted(
        motorId,
        RS03Protocol::protocolName(status.activeProtocol),
        1,
        QStringLiteral("电机已停止，准备保存当前可存储参数。"));

    QString uid;
    QString error;
    const bool ok = saveParametersInternal(status, &uid, &error);
    const QString message = ok
        ? QStringLiteral("保存命令已收到应答。参数是否真正掉电保持，需要重新上电后回读验证。")
        : QStringLiteral("保存失败：%1").arg(error);

    emit parameterSessionFinished(motorId, message);
    emit logMessage(QStringLiteral("电机 %1：%2").arg(motorId).arg(message));
    setBusy(false);
}
