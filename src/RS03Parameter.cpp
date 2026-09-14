#include "RS03Parameter.h"

#include <QtEndian>
#include <QStringList>

#include <cmath>
#include <cstring>
#include <limits>

namespace
{
RS03ParameterDefinition P(
    const uint16_t index,
    const char* name,
    const RS03ParameterType type,
    const RS03ParameterAccess access,
    const char* minimum,
    const char* maximum,
    const char* unit,
    const char* remark)
{
    RS03ParameterDefinition definition;
    definition.index = index;
    definition.name = QString::fromLatin1(name);
    definition.type = type;
    definition.access = access;
    definition.minimum = QString::fromLatin1(minimum);
    definition.maximum = QString::fromLatin1(maximum);
    definition.unit = QString::fromUtf8(unit);
    definition.remark = QString::fromUtf8(remark);
    return definition;
}

bool ParseUnsignedInteger(const QString& text, quint64* value)
{
    const QString trimmed = text.trimmed();
    if (trimmed.startsWith(QLatin1Char('-')))
    {
        return false;
    }

    bool ok = false;
    const quint64 parsed = trimmed.toULongLong(&ok, 0);
    if (ok && value != nullptr)
    {
        *value = parsed;
    }
    return ok;
}

bool ParseDouble(const QString& text, double* value)
{
    bool ok = false;
    const double parsed = text.trimmed().toDouble(&ok);
    if (ok && std::isfinite(parsed) && value != nullptr)
    {
        *value = parsed;
    }
    return ok && std::isfinite(parsed);
}

bool CheckRange(
    const RS03ParameterDefinition& definition,
    const double value,
    QString* error)
{
    if (!definition.minimum.isEmpty())
    {
        bool ok = false;
        const double minimum = definition.minimum.toDouble(&ok);
        if (ok && value < minimum)
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("输入值 %1 小于手册下限 %2。")
                             .arg(value, 0, 'g', 12)
                             .arg(definition.minimum);
            }
            return false;
        }
    }

    if (!definition.maximum.isEmpty())
    {
        bool ok = false;
        const double maximum = definition.maximum.toDouble(&ok);
        if (ok && value > maximum)
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("输入值 %1 大于手册上限 %2。")
                             .arg(value, 0, 'g', 12)
                             .arg(definition.maximum);
            }
            return false;
        }
    }

    return true;
}

template <typename T>
QByteArray EncodeLittleEndianInteger(const T value)
{
    QByteArray bytes(static_cast<int>(sizeof(T)), '\0');
    qToLittleEndian<T>(value, reinterpret_cast<uchar*>(bytes.data()));
    return bytes;
}

template <typename T>
T DecodeLittleEndianInteger(const BYTE* payload)
{
    return qFromLittleEndian<T>(reinterpret_cast<const uchar*>(payload));
}
}

bool RS03ParameterDefinition::readable() const
{
    return access != RS03ParameterAccess::WriteOnly;
}

bool RS03ParameterDefinition::writable() const
{
    return access != RS03ParameterAccess::ReadOnly;
}

bool RS03ParameterDefinition::highRisk() const
{
    switch (index)
    {
    case 0x7005: // run_mode
    case 0x7006: // iq_ref
    case 0x700A: // spd_ref
    case 0x700B: // limit_torque
    case 0x7010: // cur_kp
    case 0x7011: // cur_ki
    case 0x7014: // cur_filt_gain
    case 0x7016: // loc_ref
    case 0x7017: // limit_spd
    case 0x7018: // limit_cur
    case 0x701E: // loc_kp
    case 0x701F: // spd_kp
    case 0x7020: // spd_ki
    case 0x7021: // spd_filt_gain
    case 0x7022: // acc_rad
    case 0x7024: // vel_max
    case 0x7025: // acc_set
    case 0x7028: // cantimeout
    case 0x7029: // zero_sta
    case 0x702A: // damper
    case 0x702B: // add_offset
    case 0x702C: // alveolous_open
    case 0x702D: // iq_test
    case 0x702E: // dcc_set
        return true;
    default:
        return false;
    }
}

const QVector<RS03ParameterDefinition>& RS03Parameter::all(const MotorModel model)
{
    // 两种型号均只开放说明书“可读写单个参数列表”中的 0x70xx 接口。
    // RS03 和 RS04 的报文格式基本相同，但电流、转矩上限、部分默认值和读写属性不同。
    static const QVector<RS03ParameterDefinition> rs03Definitions = {
        P(0x7005, "run_mode", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "5", "", "运行模式。有效值为0运控、1位置PP、2速度、3电流、5位置CSP；不允许值4。"),
        P(0x7006, "iq_ref", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "-43", "43", "A", "RS03 电流模式 Iq 指令。"),
        P(0x700A, "spd_ref", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "-20", "20", "rad/s", "RS03 速度模式目标转速。"),
        P(0x700B, "limit_torque", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "60", "N·m", "RS03 转矩限制。不要在不了解机械和热限制时增大。"),
        P(0x7010, "cur_kp", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS03 电流环Kp，手册参考默认值0.17。错误设置可能导致振荡或过流。"),
        P(0x7011, "cur_ki", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS03 电流环Ki，手册参考默认值0.012。错误设置可能导致振荡或过流。"),
        P(0x7014, "cur_filt_gain", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "RS03 电流滤波系数，手册参考默认值0.1。"),
        P(0x7016, "loc_ref", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad", "位置模式角度指令。写入后在再次使能且处于对应位置模式时生效。"),
        P(0x7017, "limit_spd", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "20", "rad/s", "RS03 CSP位置模式速度限制。"),
        P(0x7018, "limit_cur", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "43", "A", "RS03 速度和位置模式电流限制。"),
        P(0x7019, "mechPos", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "rad", "负载端计圈机械角度。"),
        P(0x701A, "iqf", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "A", "Iq滤波值。"),
        P(0x701B, "mechVel", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "rad/s", "负载端转速。"),
        P(0x701C, "VBUS", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "V", "母线电压。"),
        P(0x701E, "loc_kp", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS03 位置环Kp，手册参考默认值60。"),
        P(0x701F, "spd_kp", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS03 速度环Kp，手册参考默认值6。"),
        P(0x7020, "spd_ki", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS03 速度环Ki，手册参考默认值0.02。"),
        P(0x7021, "spd_filt_gain", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS03 速度滤波值，手册参考默认值0.1。"),
        P(0x7022, "acc_rad", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s²", "RS03 速度模式加速度，手册参考默认值20。"),
        P(0x7024, "vel_max", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s", "PP位置模式速度，手册参考默认值10。"),
        P(0x7025, "acc_set", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s²", "PP位置模式加速度，手册参考默认值10。"),
        P(0x7026, "EPScan_time", RS03ParameterType::UInt16, RS03ParameterAccess::WriteOnly,
          "1", "", "", "RS03 手册标记为仅写。1代表10ms，每增加1，上报间隔增加5ms。"),
        P(0x7028, "cantimeout", RS03ParameterType::UInt32, RS03ParameterAccess::WriteOnly,
          "0", "", "", "RS03 手册标记为仅写。20000代表约1s，0关闭。"),
        P(0x7029, "zero_sta", RS03ParameterType::UInt8, RS03ParameterAccess::WriteOnly,
          "0", "1", "", "RS03 手册标记为仅写。0表示0至2π，1表示-π至π。"),
        P(0x702A, "damper", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "阻尼开关。修改会影响掉电反驱保护行为。"),
        P(0x702B, "add_offset", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad", "零位偏置。公开0x70xx参数表未给出上下限，修改前必须明确零位定义。"),
        P(0x702C, "alveolous_open", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "齿槽补偿开关。只有完成对应标定后才应开启。"),
        P(0x702D, "iq_test", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "电机初始化校准开关。重新上电后会改变初始化过程。"),
        P(0x702E, "dcc_set", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s²", "PP模式减速度，手册参考默认值10。常态下可能未启用。")
    };

    static const QVector<RS03ParameterDefinition> rs04Definitions = {
        P(0x7005, "run_mode", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "5", "", "运行模式。有效值为0运控、1位置PP、2速度、3电流、5位置CSP；不允许值4。"),
        P(0x7006, "iq_ref", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "-90", "90", "A", "RS04 电流模式 Iq 指令。"),
        P(0x700A, "spd_ref", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "-20", "20", "rad/s", "RS04 速度模式目标转速。"),
        P(0x700B, "limit_torque", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "120", "N·m", "RS04 转矩限制。不要在不了解机械和热限制时增大。"),
        P(0x7010, "cur_kp", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS04 电流环Kp，手册参考默认值0.05。错误设置可能导致振荡或过流。"),
        P(0x7011, "cur_ki", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS04 电流环Ki，手册参考默认值0.05。错误设置可能导致振荡或过流。"),
        P(0x7014, "cur_filt_gain", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "RS04 电流滤波系数，手册参考默认值0.06。"),
        P(0x7016, "loc_ref", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad", "位置模式角度指令。写入后在再次使能且处于对应位置模式时生效。"),
        P(0x7017, "limit_spd", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "20", "rad/s", "RS04 CSP位置模式速度限制。"),
        P(0x7018, "limit_cur", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "0", "90", "A", "RS04 速度和位置模式电流限制。"),
        P(0x7019, "mechPos", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "rad", "负载端计圈机械角度。"),
        P(0x701A, "iqf", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "-90", "90", "A", "RS04 Iq滤波值。"),
        P(0x701B, "mechVel", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "rad/s", "负载端转速。"),
        P(0x701C, "VBUS", RS03ParameterType::Float32, RS03ParameterAccess::ReadOnly,
          "", "", "V", "母线电压。"),
        P(0x701E, "loc_kp", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS04 位置环Kp，手册参考默认值80。"),
        P(0x701F, "spd_kp", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS04 速度环Kp，手册参考默认值6。"),
        P(0x7020, "spd_ki", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS04 速度环Ki，手册参考默认值0.02。"),
        P(0x7021, "spd_filt_gain", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "", "RS04 速度滤波值，手册参考默认值0.1。"),
        P(0x7022, "acc_rad", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s²", "RS04 速度模式加速度，手册参考默认值10。"),
        P(0x7024, "vel_max", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s", "RS04 PP位置模式速度，手册参考默认值10。"),
        P(0x7025, "acc_set", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s²", "RS04 PP位置模式加速度，手册参考默认值10。"),
        P(0x7026, "EPScan_time", RS03ParameterType::UInt16, RS03ParameterAccess::ReadWrite,
          "1", "", "", "RS04 主动上报时间设置。1代表10ms，每增加1，上报间隔增加5ms。"),
        P(0x7028, "cantimeout", RS03ParameterType::UInt32, RS03ParameterAccess::ReadWrite,
          "0", "", "", "RS04 CAN超时阈值。20000代表约1s，0关闭。"),
        P(0x7029, "zero_sta", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "RS04 零点标志位。0表示0至2π，1表示-π至π。"),
        P(0x702A, "damper", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "阻尼开关。修改会影响掉电反驱保护行为。"),
        P(0x702B, "add_offset", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad", "RS04 零位偏置。公开0x70xx参数表未给出上下限，修改前必须明确零位定义。"),
        P(0x702C, "alveolous_open", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "齿槽补偿开关。只有完成对应标定后才应开启。"),
        P(0x702D, "iq_test", RS03ParameterType::UInt8, RS03ParameterAccess::ReadWrite,
          "0", "1", "", "电机初始化校准开关。重新上电后会改变初始化过程。"),
        P(0x702E, "dcc_set", RS03ParameterType::Float32, RS03ParameterAccess::ReadWrite,
          "", "", "rad/s²", "RS04 PP模式减速度，手册参考默认值10。常态下可能未启用。")
    };

    static const QVector<RS03ParameterDefinition> emptyDefinitions;
    if (model == MotorModel::RS04)
    {
        return rs04Definitions;
    }
    if (model == MotorModel::RS03)
    {
        return rs03Definitions;
    }
    return emptyDefinitions;
}

const RS03ParameterDefinition* RS03Parameter::find(const MotorModel model, const uint16_t index)
{
    const QVector<RS03ParameterDefinition>& definitions = all(model);
    for (const RS03ParameterDefinition& definition : definitions)
    {
        if (definition.index == index)
        {
            return &definition;
        }
    }
    return nullptr;
}

const QVector<RS03ParameterDefinition>& RS03Parameter::all()
{
    return all(MotorModel::RS03);
}

const RS03ParameterDefinition* RS03Parameter::find(const uint16_t index)
{
    return find(MotorModel::RS03, index);
}

QString RS03Parameter::indexText(const uint16_t index)
{
    return QStringLiteral("0x%1").arg(index, 4, 16, QLatin1Char('0')).toUpper();
}

QString RS03Parameter::typeName(const RS03ParameterType type)
{
    switch (type)
    {
    case RS03ParameterType::UInt8:
        return QStringLiteral("uint8");
    case RS03ParameterType::UInt16:
        return QStringLiteral("uint16");
    case RS03ParameterType::UInt32:
        return QStringLiteral("uint32");
    case RS03ParameterType::Float32:
        return QStringLiteral("float");
    }
    return QStringLiteral("未知");
}

QString RS03Parameter::accessName(const RS03ParameterAccess access)
{
    switch (access)
    {
    case RS03ParameterAccess::ReadOnly:
        return QStringLiteral("只读");
    case RS03ParameterAccess::ReadWrite:
        return QStringLiteral("读/写");
    case RS03ParameterAccess::WriteOnly:
        return QStringLiteral("仅写");
    }
    return QStringLiteral("未知");
}

int RS03Parameter::payloadSize(const RS03ParameterType type)
{
    switch (type)
    {
    case RS03ParameterType::UInt8:
        return 1;
    case RS03ParameterType::UInt16:
        return 2;
    case RS03ParameterType::UInt32:
    case RS03ParameterType::Float32:
        return 4;
    }
    return 0;
}

bool RS03Parameter::encodeValue(
    const RS03ParameterDefinition& definition,
    const QString& text,
    QByteArray* payload,
    QString* normalizedValue,
    QString* error)
{
    if (payload == nullptr)
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("内部错误：输出缓冲区为空。");
        }
        return false;
    }

    if (!definition.writable())
    {
        if (error != nullptr)
        {
            *error = QStringLiteral("该参数为只读参数。");
        }
        return false;
    }

    QByteArray encoded;
    QString normalized;

    switch (definition.type)
    {
    case RS03ParameterType::UInt8:
    {
        quint64 value = 0;
        if (!ParseUnsignedInteger(text, &value) || value > std::numeric_limits<quint8>::max())
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("请输入0至255范围内的uint8数值，可使用0x前缀十六进制。");
            }
            return false;
        }
        if (!CheckRange(definition, static_cast<double>(value), error))
        {
            return false;
        }
        if (definition.index == 0x7005 &&
            value != 0 && value != 1 && value != 2 && value != 3 && value != 5)
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("run_mode只允许0、1、2、3或5。");
            }
            return false;
        }
        encoded.append(static_cast<char>(static_cast<quint8>(value)));
        normalized = QString::number(value);
        break;
    }
    case RS03ParameterType::UInt16:
    {
        quint64 value = 0;
        if (!ParseUnsignedInteger(text, &value) || value > std::numeric_limits<quint16>::max())
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("请输入uint16范围内的数值，可使用0x前缀十六进制。");
            }
            return false;
        }
        if (!CheckRange(definition, static_cast<double>(value), error))
        {
            return false;
        }
        encoded = EncodeLittleEndianInteger<quint16>(static_cast<quint16>(value));
        normalized = QString::number(value);
        break;
    }
    case RS03ParameterType::UInt32:
    {
        quint64 value = 0;
        if (!ParseUnsignedInteger(text, &value) || value > std::numeric_limits<quint32>::max())
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("请输入uint32范围内的数值，可使用0x前缀十六进制。");
            }
            return false;
        }
        if (!CheckRange(definition, static_cast<double>(value), error))
        {
            return false;
        }
        encoded = EncodeLittleEndianInteger<quint32>(static_cast<quint32>(value));
        normalized = QString::number(value);
        break;
    }
    case RS03ParameterType::Float32:
    {
        double value = 0.0;
        if (!ParseDouble(text, &value))
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("请输入有效的有限浮点数。");
            }
            return false;
        }
        if (value < -std::numeric_limits<float>::max() || value > std::numeric_limits<float>::max())
        {
            if (error != nullptr)
            {
                *error = QStringLiteral("浮点数超出float32范围。");
            }
            return false;
        }
        if (!CheckRange(definition, value, error))
        {
            return false;
        }
        const float floatValue = static_cast<float>(value);
        quint32 raw = 0;
        std::memcpy(&raw, &floatValue, sizeof(raw));
        encoded = EncodeLittleEndianInteger<quint32>(raw);
        normalized = QString::number(floatValue, 'g', 9);
        break;
    }
    }

    *payload = encoded;
    if (normalizedValue != nullptr)
    {
        *normalizedValue = normalized;
    }
    return true;
}

QString RS03Parameter::decodeValue(
    const RS03ParameterDefinition& definition,
    const BYTE* payload,
    const int payloadLength)
{
    if (payload == nullptr || payloadLength <= 0)
    {
        return QString();
    }

    switch (definition.type)
    {
    case RS03ParameterType::UInt8:
        return QString::number(payload[0]);
    case RS03ParameterType::UInt16:
        return payloadLength >= 2
            ? QString::number(DecodeLittleEndianInteger<quint16>(payload))
            : QString();
    case RS03ParameterType::UInt32:
        return payloadLength >= 4
            ? QString::number(DecodeLittleEndianInteger<quint32>(payload))
            : QString();
    case RS03ParameterType::Float32:
    {
        if (payloadLength < 4)
        {
            return QString();
        }
        const quint32 raw = DecodeLittleEndianInteger<quint32>(payload);
        float value = 0.0f;
        std::memcpy(&value, &raw, sizeof(value));
        return std::isfinite(value)
            ? QString::number(value, 'g', 9)
            : QStringLiteral("非有限值");
    }
    }
    return QString();
}

QString RS03Parameter::payloadHex(const BYTE* payload, const int payloadLength)
{
    if (payload == nullptr || payloadLength <= 0)
    {
        return QString();
    }

    QStringList bytes;
    for (int i = 0; i < payloadLength; ++i)
    {
        bytes.push_back(QStringLiteral("%1")
                            .arg(payload[i], 2, 16, QLatin1Char('0'))
                            .toUpper());
    }
    return bytes.join(QLatin1Char(' '));
}
