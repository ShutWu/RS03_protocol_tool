#include "CanWorker.h"

#include <QElapsedTimer>
#include <QRegularExpression>
#include <QStringList>
#include <QSet>
#include <QThread>

#include <algorithm>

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

void CanWorker::loadConfig(const QString& path)
{
    if (busy_)
    {
        emit configLoaded(false, QStringLiteral("当前操作尚未结束，无法加载配置。"));
        return;
    }

    CanConfig loaded;
    QString error;
    if (!CanConfig::loadFromFile(path, &loaded, &error))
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
    configPath_ = path;
    configReady_ = true;
    motorStatus_.clear();

    emit configLoaded(
        true,
        QStringLiteral("配置加载成功。CAN 盒 %1 个，逻辑通道 %2 个，电机 18 个。")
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
                     .arg(device.hardwareType.isEmpty() ? QStringLiteral("未知") : device.hardwareType)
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

MotorProtocolStatus CanWorker::probeMotor(
    const int motorId,
    const bool allowMitStopFallback)
{
    MotorProtocolStatus status;
    status.motorId = motorId;
    status.logicalChannel = config_.logicalChannelForMotor(motorId);

    if (status.logicalChannel < 0)
    {
        status.resultText = QStringLiteral("配置中找不到电机通道");
        return status;
    }

    // 丢弃该通道中先前操作遗留的旧帧，避免离线电机被历史反馈误判为在线。
    adapter_.drain(status.logicalChannel, 512);

    const int timeout = config_.scan.replyTimeoutMs;
    const int retries = config_.scan.retries;
    const int gap = config_.scan.interCommandGapMs;

    for (int attempt = 1; attempt <= retries; ++attempt)
    {
        const VCI_CAN_OBJ query = RS03Protocol::makePrivateReadProtocolFrame(motorId, config_.hostId);
        if (!transmitWithLog(
                status.logicalChannel,
                query,
                QStringLiteral("读取电机 %1 私有协议 protocol_1，尝试 %2/%3")
                    .arg(motorId)
                    .arg(attempt)
                    .arg(retries)))
        {
            continue;
        }

        int storedProtocol = -1;
        VCI_CAN_OBJ reply{};
        const bool found = waitForFrame(
            status.logicalChannel,
            timeout,
            [motorId, this, &storedProtocol](const VCI_CAN_OBJ& frame)
            {
                return RS03Protocol::decodePrivateReadProtocolReply(
                    frame,
                    motorId,
                    config_.hostId,
                    &storedProtocol);
            },
            &reply);

        if (found)
        {
            status.online = true;
            status.activeProtocol = RS03ProtocolType::Private;
            status.storedProtocol = storedProtocol;
            status.detectionMethod = QStringLiteral("私有协议参数读取");
            status.resultText = QStringLiteral("在线");
            if (storedProtocol != static_cast<int>(RS03ProtocolType::Private))
            {
                status.pendingText = QStringLiteral("当前私有，重启后为 %1")
                                         .arg(RS03Protocol::protocolNameFromStoredValue(storedProtocol));
            }
            return status;
        }

        QThread::msleep(static_cast<unsigned long>(gap));
    }

    // 旧版私有协议固件可能不支持通过类型 17 读取 0x2025。
    // 使用停止帧的类型 2 回包确认当前活动协议，且不会使能或驱动电机。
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
                return RS03Protocol::isPrivateFeedbackReply(
                    frame,
                    motorId,
                    config_.hostId);
            },
            &reply);

        if (found)
        {
            status.online = true;
            status.activeProtocol = RS03ProtocolType::Private;
            status.storedProtocol = -1;
            status.detectionMethod = QStringLiteral("私有协议停止帧回包，旧固件兼容探测");
            status.resultText = QStringLiteral("在线，无法读取 protocol_1");
            return status;
        }

        QThread::msleep(static_cast<unsigned long>(gap));
    }

    for (int attempt = 1; attempt <= retries; ++attempt)
    {
        const VCI_CAN_OBJ query = RS03Protocol::makeMitReadProtocolFrame(motorId);
        if (!transmitWithLog(
                status.logicalChannel,
                query,
                QStringLiteral("读取电机 %1 MIT protocol_1，尝试 %2/%3")
                    .arg(motorId)
                    .arg(attempt)
                    .arg(retries)))
        {
            continue;
        }

        int storedProtocol = -1;
        VCI_CAN_OBJ reply{};
        const bool found = waitForFrame(
            status.logicalChannel,
            timeout,
            [motorId, &storedProtocol](const VCI_CAN_OBJ& frame)
            {
                return RS03Protocol::decodeMitReadProtocolReply(
                    frame,
                    motorId,
                    &storedProtocol);
            },
            &reply);

        if (found)
        {
            status.online = true;
            status.activeProtocol = RS03ProtocolType::Mit;
            status.storedProtocol = storedProtocol;
            status.detectionMethod = QStringLiteral("MIT 参数读取");
            status.resultText = QStringLiteral("在线");
            if (storedProtocol != static_cast<int>(RS03ProtocolType::Mit))
            {
                status.pendingText = QStringLiteral("当前 MIT，重启后为 %1")
                                         .arg(RS03Protocol::protocolNameFromStoredValue(storedProtocol));
            }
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
                status.storedProtocol = -1;
                status.detectionMethod = QStringLiteral("MIT 停止帧回包，旧固件兼容探测");
                status.resultText = QStringLiteral("在线，无法读取 protocol_1");
                return status;
            }

            QThread::msleep(static_cast<unsigned long>(gap));
        }
    }

    status.online = false;
    status.activeProtocol = RS03ProtocolType::Unknown;
    status.storedProtocol = -1;
    status.detectionMethod = QStringLiteral("无响应");
    status.resultText = QStringLiteral("离线或协议/固件不匹配");
    return status;
}

void CanWorker::emitMotorStatus(const MotorProtocolStatus& status)
{
    const QString stored = status.storedProtocol < 0
        ? QStringLiteral("未知")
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
    emit logMessage(QStringLiteral("开始扫描 18 个 RS03。分别尝试私有协议和 MIT 的参数读取，并使用各自的停止帧回包兼容旧固件。"));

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
            status.storedProtocol = static_cast<int>(target);
            ++skippedCount;
            motorStatus_.insert(id, status);
            emitMotorStatus(status);
            emit progressChanged(index + 1, ids.size(), QStringLiteral("电机 %1 已是目标协议").arg(id));
            continue;
        }

        if (status.storedProtocol == static_cast<int>(target))
        {
            status.resultText = QStringLiteral("目标协议已写入，等待断电重启");
            status.pendingText = QStringLiteral("重启后为 %1").arg(RS03Protocol::protocolName(target));
            ++skippedCount;
            motorStatus_.insert(id, status);
            emitMotorStatus(status);
            emit progressChanged(index + 1, ids.size(), QStringLiteral("电机 %1 等待重启").arg(id));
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
