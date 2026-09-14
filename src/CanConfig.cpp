#include "CanConfig.h"

#include "RobotConfig.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>

namespace
{
void SetError(QString* error, const QString& message)
{
    if (error != nullptr)
    {
        *error = message;
    }
}
}

bool CanConfig::isValid(QString* error) const
{
    if (bitrate != 1000000)
    {
        SetError(error, QStringLiteral("当前版本仅支持 1 Mbps。配置 bitrate 必须为 1000000。"));
        return false;
    }

    if (hostId < 0 || hostId > 0xFF)
    {
        SetError(error, QStringLiteral("host_id 必须在 0 到 255 之间。"));
        return false;
    }

    if (deviceSerialNumbers.isEmpty())
    {
        SetError(error, QStringLiteral("device_serial_numbers 不能为空。"));
        return false;
    }

    QSet<QString> serialSet;
    for (int i = 0; i < deviceSerialNumbers.size(); ++i)
    {
        const QString serial = deviceSerialNumbers.at(i).trimmed();
        if (serial.isEmpty())
        {
            SetError(error, QStringLiteral("设备槽 %1 的序列号为空。").arg(i));
            return false;
        }
        if (serialSet.contains(serial))
        {
            SetError(error, QStringLiteral("设备序列号重复：%1").arg(serial));
            return false;
        }
        serialSet.insert(serial);
    }

    if (logicalChannels.isEmpty())
    {
        SetError(error, QStringLiteral("logical_channels 不能为空。"));
        return false;
    }

    QSet<int> motorSet;
    for (int logical = 0; logical < logicalChannels.size(); ++logical)
    {
        const LogicalChannelConfig& channel = logicalChannels.at(logical);
        if (channel.deviceSlot < 0 || channel.deviceSlot >= deviceSerialNumbers.size())
        {
            SetError(error, QStringLiteral("逻辑通道 %1 的 device_slot 无效。").arg(logical));
            return false;
        }
        if (channel.canIndex < 0 || channel.canIndex > 1)
        {
            SetError(error, QStringLiteral("逻辑通道 %1 的 can_index 必须为 0 或 1。").arg(logical));
            return false;
        }
        if (channel.motorIds.isEmpty())
        {
            SetError(error, QStringLiteral("逻辑通道 %1 未配置电机 ID。").arg(logical));
            return false;
        }

        for (const int id : channel.motorIds)
        {
            if (id < 1 || id > 18)
            {
                SetError(error, QStringLiteral("RobStride 关节电机 ID 必须在 1 到 18 之间，当前为 %1。").arg(id));
                return false;
            }
            if (motorSet.contains(id))
            {
                SetError(error, QStringLiteral("电机 ID %1 被重复分配。").arg(id));
                return false;
            }
            motorSet.insert(id);
        }
    }

    for (int id = 1; id <= 18; ++id)
    {
        if (!motorSet.contains(id))
        {
            SetError(error, QStringLiteral("电机 ID %1 未配置到任何逻辑 CAN 通道。").arg(id));
            return false;
        }
    }

    if (!motorModels.isEmpty())
    {
        for (int id = 1; id <= 18; ++id)
        {
            const MotorModel model = motorModelForMotor(id);
            if (!MotorModels::isRobStride(model))
            {
                SetError(error, QStringLiteral("电机 ID %1 的型号必须为 RS03 或 RS04，当前为 %2。")
                                    .arg(id)
                                    .arg(MotorModels::toString(model)));
                return false;
            }
        }
    }

    if (scan.replyTimeoutMs < 5 || scan.replyTimeoutMs > 1000)
    {
        SetError(error, QStringLiteral("scan.reply_timeout_ms 应在 5 到 1000 ms 之间。"));
        return false;
    }
    if (scan.interCommandGapMs < 0 || scan.interCommandGapMs > 1000)
    {
        SetError(error, QStringLiteral("scan.inter_command_gap_ms 应在 0 到 1000 ms 之间。"));
        return false;
    }
    if (scan.retries < 1 || scan.retries > 10)
    {
        SetError(error, QStringLiteral("scan.retries 应在 1 到 10 之间。"));
        return false;
    }

    if (parameterTransaction.stopReplyTimeoutMs < 20 || parameterTransaction.stopReplyTimeoutMs > 2000)
    {
        SetError(error, QStringLiteral("parameter_transaction.stop_reply_timeout_ms 应在 20 到 2000 ms 之间。"));
        return false;
    }
    if (parameterTransaction.settleAfterStopMs < 0 || parameterTransaction.settleAfterStopMs > 1000)
    {
        SetError(error, QStringLiteral("parameter_transaction.settle_after_stop_ms 应在 0 到 1000 ms 之间。"));
        return false;
    }
    if (parameterTransaction.parameterReplyTimeoutMs < 20 || parameterTransaction.parameterReplyTimeoutMs > 5000)
    {
        SetError(error, QStringLiteral("parameter_transaction.parameter_reply_timeout_ms 应在 20 到 5000 ms 之间。"));
        return false;
    }
    if (parameterTransaction.retryGapMs < 0 || parameterTransaction.retryGapMs > 1000)
    {
        SetError(error, QStringLiteral("parameter_transaction.retry_gap_ms 应在 0 到 1000 ms 之间。"));
        return false;
    }
    if (parameterTransaction.retries < 1 || parameterTransaction.retries > 10)
    {
        SetError(error, QStringLiteral("parameter_transaction.retries 应在 1 到 10 之间。"));
        return false;
    }
    if (parameterTransaction.maxUnmatchedFrameLogs < 0 || parameterTransaction.maxUnmatchedFrameLogs > 500)
    {
        SetError(error, QStringLiteral("parameter_transaction.max_unmatched_frame_logs 应在 0 到 500 之间。"));
        return false;
    }

    return true;
}

int CanConfig::logicalChannelForMotor(const int motorId) const
{
    return motorToLogicalChannel.value(motorId, -1);
}

MotorModel CanConfig::motorModelForMotor(const int motorId) const
{
    return motorModels.value(motorId, MotorModel::Unknown);
}

QString CanConfig::logicalChannelName(const int logicalIndex) const
{
    if (logicalIndex < 0 || logicalIndex >= logicalChannels.size())
    {
        return QStringLiteral("未知");
    }

    const QString configuredName = logicalChannels.at(logicalIndex).name.trimmed();
    return configuredName.isEmpty()
        ? QStringLiteral("CAN%1").arg(logicalIndex)
        : configuredName;
}

bool CanConfig::loadFromFile(const QString& path, CanConfig* out, QString* error)
{
    if (out == nullptr)
    {
        SetError(error, QStringLiteral("输出配置对象为空。"));
        return false;
    }

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
    {
        SetError(error, QStringLiteral("无法打开配置文件：%1").arg(path));
        return false;
    }

    QJsonParseError parseError{};
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        SetError(error, QStringLiteral("JSON 配置解析失败：%1").arg(parseError.errorString()));
        return false;
    }

    const QJsonObject root = document.object();
    CanConfig config;
    config.bitrate = root.value(QStringLiteral("bitrate")).toInt(1000000);
    config.hostId = root.value(QStringLiteral("host_id")).toInt(0xFD);

    const QJsonArray serials = root.value(QStringLiteral("device_serial_numbers")).toArray();
    for (const QJsonValue& value : serials)
    {
        config.deviceSerialNumbers.push_back(value.toString().trimmed());
    }

    const QJsonArray channels = root.value(QStringLiteral("logical_channels")).toArray();
    for (const QJsonValue& value : channels)
    {
        if (!value.isObject())
        {
            continue;
        }

        const QJsonObject object = value.toObject();
        LogicalChannelConfig channel;
        channel.name = object.value(QStringLiteral("name")).toString();
        channel.deviceSlot = object.value(QStringLiteral("device_slot")).toInt(-1);
        channel.canIndex = object.value(QStringLiteral("can_index")).toInt(-1);

        const QJsonArray motorIds = object.value(QStringLiteral("motor_ids")).toArray();
        for (const QJsonValue& idValue : motorIds)
        {
            channel.motorIds.push_back(idValue.toInt(-1));
        }

        config.logicalChannels.push_back(channel);
    }

    const QJsonObject scan = root.value(QStringLiteral("scan")).toObject();
    config.scan.replyTimeoutMs = scan.value(QStringLiteral("reply_timeout_ms")).toInt(35);
    config.scan.interCommandGapMs = scan.value(QStringLiteral("inter_command_gap_ms")).toInt(3);
    config.scan.retries = scan.value(QStringLiteral("retries")).toInt(2);

    QJsonObject parameter = root.value(QStringLiteral("parameter_transaction")).toObject();
    if (parameter.isEmpty())
    {
        parameter = root.value(QStringLiteral("mit_parameter")).toObject();
    }
    config.parameterTransaction.stopReplyTimeoutMs =
        parameter.value(QStringLiteral("stop_reply_timeout_ms")).toInt(150);
    config.parameterTransaction.settleAfterStopMs =
        parameter.value(QStringLiteral("settle_after_stop_ms")).toInt(30);
    config.parameterTransaction.parameterReplyTimeoutMs =
        parameter.value(QStringLiteral("parameter_reply_timeout_ms")).toInt(250);
    config.parameterTransaction.retryGapMs =
        parameter.value(QStringLiteral("retry_gap_ms")).toInt(20);
    config.parameterTransaction.retries =
        parameter.value(QStringLiteral("retries")).toInt(3);
    config.parameterTransaction.maxUnmatchedFrameLogs =
        parameter.value(QStringLiteral("max_unmatched_frame_logs")).toInt(32);

    config.motorToLogicalChannel.clear();
    for (int logical = 0; logical < config.logicalChannels.size(); ++logical)
    {
        for (const int id : config.logicalChannels.at(logical).motorIds)
        {
            config.motorToLogicalChannel.insert(id, logical);
        }
    }

    QString validationError;
    if (!config.isValid(&validationError))
    {
        SetError(error, validationError);
        return false;
    }

    *out = config;
    return true;
}


bool CanConfig::loadFromFiles(
    const QString& toolConfigPath,
    const QString& robotYamlPath,
    CanConfig* out,
    QString* error)
{
    if (out == nullptr)
    {
        SetError(error, QStringLiteral("输出配置对象为空。"));
        return false;
    }

    CanConfig config;
    QString toolError;
    if (!CanConfig::loadFromFile(toolConfigPath, &config, &toolError))
    {
        SetError(error, QStringLiteral("通信配置加载失败：%1").arg(toolError));
        return false;
    }

    RobotConfig robot;
    QString robotError;
    if (!RobotConfig::loadFromYaml(robotYamlPath, &robot, &robotError))
    {
        SetError(error, QStringLiteral("机器人配置加载失败：%1").arg(robotError));
        return false;
    }

    config.robotId = robot.robotId;
    config.robotConfigPath = robot.sourcePath;
    config.deviceSerialNumbers = robot.deviceSerialNumbers;
    config.motorModels = robot.motorModelsById;

    config.logicalChannels.clear();
    config.motorToLogicalChannel.clear();
    for (int logical = 0; logical < 3; ++logical)
    {
        LogicalChannelConfig channel;
        channel.name = QStringLiteral("CAN%1").arg(logical);
        channel.deviceSlot = robot.logicalDeviceIndices.at(logical);
        channel.canIndex = robot.logicalCanIndices.at(logical);
        const int firstMotorId = logical * 6 + 1;
        for (int offset = 0; offset < 6; ++offset)
        {
            const int motorId = firstMotorId + offset;
            channel.motorIds.push_back(motorId);
            config.motorToLogicalChannel.insert(motorId, logical);
        }
        config.logicalChannels.push_back(channel);
    }

    QString validationError;
    if (!config.isValid(&validationError))
    {
        SetError(error, validationError);
        return false;
    }

    *out = config;
    return true;
}
