#include "RobotConfig.h"

#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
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

QString StripYamlComment(const QString& line)
{
    bool inSingle = false;
    bool inDouble = false;
    for (int i = 0; i < line.size(); ++i)
    {
        const QChar c = line.at(i);
        if (c == QLatin1Char('\'') && !inDouble)
        {
            inSingle = !inSingle;
        }
        else if (c == QLatin1Char('"') && !inSingle)
        {
            inDouble = !inDouble;
        }
        else if (c == QLatin1Char('#') && !inSingle && !inDouble)
        {
            return line.left(i);
        }
    }
    return line;
}

bool ExtractYamlValue(const QString& text, const QString& key, QString* value)
{
    const QStringList rawLines = text.split(QLatin1Char('\n'));
    const QRegularExpression expression(
        QStringLiteral("^\\s*%1\\s*:\\s*(.*)$")
            .arg(QRegularExpression::escape(key)));

    for (int lineIndex = 0; lineIndex < rawLines.size(); ++lineIndex)
    {
        const QString cleanLine = StripYamlComment(rawLines.at(lineIndex));
        const QRegularExpressionMatch match = expression.match(cleanLine);
        if (!match.hasMatch())
        {
            continue;
        }

        QString result = match.captured(1).trimmed();
        if (!result.startsWith(QLatin1Char('[')))
        {
            if (value != nullptr)
            {
                *value = result;
            }
            return true;
        }

        int depth = 0;
        bool inSingle = false;
        bool inDouble = false;
        auto updateDepth = [&depth, &inSingle, &inDouble](const QString& part)
        {
            for (const QChar c : part)
            {
                if (c == QLatin1Char('\'') && !inDouble)
                {
                    inSingle = !inSingle;
                }
                else if (c == QLatin1Char('"') && !inSingle)
                {
                    inDouble = !inDouble;
                }
                else if (!inSingle && !inDouble)
                {
                    if (c == QLatin1Char('['))
                    {
                        ++depth;
                    }
                    else if (c == QLatin1Char(']'))
                    {
                        --depth;
                    }
                }
            }
        };

        updateDepth(result);
        while (depth > 0 && ++lineIndex < rawLines.size())
        {
            const QString continuation = StripYamlComment(rawLines.at(lineIndex)).trimmed();
            if (!continuation.isEmpty())
            {
                result += QLatin1Char(' ');
                result += continuation;
                updateDepth(continuation);
            }
        }

        if (depth != 0)
        {
            return false;
        }
        if (value != nullptr)
        {
            *value = result;
        }
        return true;
    }
    return false;
}

QString ParseScalarString(QString value)
{
    value = value.trimmed();
    if (value.size() >= 2)
    {
        const QChar first = value.front();
        const QChar last = value.back();
        if ((first == QLatin1Char('"') && last == QLatin1Char('"')) ||
            (first == QLatin1Char('\'') && last == QLatin1Char('\'')))
        {
            value = value.mid(1, value.size() - 2);
        }
    }
    return value.trimmed();
}

QStringList ParseStringArray(const QString& text)
{
    QStringList values;
    QRegularExpression quoted(QStringLiteral("[\"']([^\"']*)[\"']"));
    QRegularExpressionMatchIterator iterator = quoted.globalMatch(text);
    while (iterator.hasNext())
    {
        values.push_back(iterator.next().captured(1).trimmed());
    }

    if (!values.isEmpty())
    {
        return values;
    }

    QString body = text.trimmed();
    if (body.startsWith(QLatin1Char('[')) && body.endsWith(QLatin1Char(']')))
    {
        body = body.mid(1, body.size() - 2);
    }
    for (const QString& part : body.split(QLatin1Char(','), Qt::SkipEmptyParts))
    {
        values.push_back(ParseScalarString(part));
    }
    return values;
}

QVector<int> ParseIntegerArray(const QString& text, bool* ok)
{
    QVector<int> values;
    bool allOk = true;
    QString body = text.trimmed();
    if (body.startsWith(QLatin1Char('[')) && body.endsWith(QLatin1Char(']')))
    {
        body = body.mid(1, body.size() - 2);
    }

    for (const QString& part : body.split(QLatin1Char(','), Qt::SkipEmptyParts))
    {
        bool partOk = false;
        const int value = part.trimmed().toInt(&partOk, 0);
        if (!partOk)
        {
            allOk = false;
            break;
        }
        values.push_back(value);
    }

    if (ok != nullptr)
    {
        *ok = allOk;
    }
    return allOk ? values : QVector<int>();
}
}

bool RobotConfig::isValid(QString* error) const
{
    if (robotId.trimmed().isEmpty())
    {
        SetError(error, QStringLiteral("robot_main.robot_id 不能为空。"));
        return false;
    }

    if (motorModelSlots.size() != 24)
    {
        SetError(error, QStringLiteral("robot_motor.motor_model 必须包含 24 个 [branch][body] 槽位，当前为 %1 个。")
                            .arg(motorModelSlots.size()));
        return false;
    }

    if (logicalDeviceIndices.size() != 3 || logicalCanIndices.size() != 3)
    {
        SetError(error, QStringLiteral("robot_can.logical_device_ind 和 robot_can.logical_can_ind 都必须包含 3 项，对应 CAN0/CAN1/CAN2。"));
        return false;
    }

    if (deviceSerialNumbers.isEmpty())
    {
        SetError(error, QStringLiteral("robot_can.device_serial_numbers 不能为空。"));
        return false;
    }

    QSet<QString> serials;
    for (const QString& serialRaw : deviceSerialNumbers)
    {
        const QString serial = serialRaw.trimmed();
        if (serial.isEmpty())
        {
            SetError(error, QStringLiteral("robot_can.device_serial_numbers 中存在空序列号。"));
            return false;
        }
        if (serials.contains(serial))
        {
            SetError(error, QStringLiteral("机器人 YAML 中 CAN 盒序列号重复：%1").arg(serial));
            return false;
        }
        serials.insert(serial);
    }

    for (int logical = 0; logical < 3; ++logical)
    {
        const int deviceSlot = logicalDeviceIndices.at(logical);
        const int canIndex = logicalCanIndices.at(logical);
        if (deviceSlot < 0 || deviceSlot >= deviceSerialNumbers.size())
        {
            SetError(error, QStringLiteral("CAN%1 的 logical_device_ind=%2 超出 device_serial_numbers 范围。")
                                .arg(logical)
                                .arg(deviceSlot));
            return false;
        }
        if (canIndex < 0 || canIndex > 1)
        {
            SetError(error, QStringLiteral("CAN%1 的 logical_can_ind 必须为 0 或 1，当前为 %2。")
                                .arg(logical)
                                .arg(canIndex));
            return false;
        }
    }

    for (int id = 1; id <= 18; ++id)
    {
        const MotorModel model = motorModelForId(id);
        if (!MotorModels::isRobStride(model))
        {
            SetError(error, QStringLiteral("机器人 YAML 中关节电机 ID %1 的型号为 %2。协议工具要求 ID 1 至 18 均为 RS03 或 RS04。")
                                .arg(id)
                                .arg(MotorModels::toString(model)));
            return false;
        }
    }

    return true;
}

MotorModel RobotConfig::motorModelForId(const int motorId) const
{
    return motorModelsById.value(motorId, MotorModel::Unknown);
}

QString RobotConfig::summary() const
{
    int rs03Count = 0;
    int rs04Count = 0;
    for (int id = 1; id <= 18; ++id)
    {
        switch (motorModelForId(id))
        {
        case MotorModel::RS03:
            ++rs03Count;
            break;
        case MotorModel::RS04:
            ++rs04Count;
            break;
        default:
            break;
        }
    }

    return QStringLiteral("机器人 %1，关节电机 RS03=%2，RS04=%3，CAN盒=%4 个。")
        .arg(robotId)
        .arg(rs03Count)
        .arg(rs04Count)
        .arg(deviceSerialNumbers.size());
}

bool RobotConfig::loadFromYaml(const QString& path, RobotConfig* out, QString* error)
{
    if (out == nullptr)
    {
        SetError(error, QStringLiteral("输出机器人配置对象为空。"));
        return false;
    }

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        SetError(error, QStringLiteral("无法打开机器人 YAML：%1").arg(path));
        return false;
    }
    const QString text = QString::fromUtf8(file.readAll());

    QString robotIdValue;
    QString motorModelsValue;
    QString logicalDeviceValue;
    QString logicalCanValue;
    QString serialValue;

    if (!ExtractYamlValue(text, QStringLiteral("robot_main.robot_id"), &robotIdValue) ||
        !ExtractYamlValue(text, QStringLiteral("robot_motor.motor_model"), &motorModelsValue) ||
        !ExtractYamlValue(text, QStringLiteral("robot_can.logical_device_ind"), &logicalDeviceValue) ||
        !ExtractYamlValue(text, QStringLiteral("robot_can.logical_can_ind"), &logicalCanValue) ||
        !ExtractYamlValue(text, QStringLiteral("robot_can.device_serial_numbers"), &serialValue))
    {
        SetError(error, QStringLiteral(
            "机器人 YAML 缺少协议工具所需字段。必须包含 robot_main.robot_id、robot_motor.motor_model、"
            "robot_can.logical_device_ind、robot_can.logical_can_ind 和 robot_can.device_serial_numbers。"));
        return false;
    }

    RobotConfig config;
    config.sourcePath = QFileInfo(path).absoluteFilePath();
    config.robotId = ParseScalarString(robotIdValue);
    config.motorModelSlots = ParseStringArray(motorModelsValue);
    config.deviceSerialNumbers = ParseStringArray(serialValue);

    bool deviceOk = false;
    bool canOk = false;
    config.logicalDeviceIndices = ParseIntegerArray(logicalDeviceValue, &deviceOk);
    config.logicalCanIndices = ParseIntegerArray(logicalCanValue, &canOk);
    if (!deviceOk || !canOk)
    {
        SetError(error, QStringLiteral("机器人 YAML 的 CAN 逻辑索引数组解析失败。"));
        return false;
    }

    if (config.motorModelSlots.size() == 24)
    {
        int motorId = 1;
        for (int branch = 0; branch < 6; ++branch)
        {
            for (int body = 0; body < 3; ++body)
            {
                const int slot = branch * 4 + body;
                config.motorModelsById.insert(
                    motorId,
                    MotorModels::fromString(config.motorModelSlots.at(slot)));
                ++motorId;
            }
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
