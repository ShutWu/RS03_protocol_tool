#include "MotorModel.h"

namespace
{
const MotorProtocolSpec kRS03Spec{
    -12.57f, 12.57f,
    -20.0f, 20.0f,
    -60.0f, 60.0f,
    0.0f, 5000.0f,
    0.0f, 100.0f,
    43.0f,
    0x2025};

const MotorProtocolSpec kRS04Spec{
    -12.57f, 12.57f,
    -15.0f, 15.0f,
    -120.0f, 120.0f,
    0.0f, 5000.0f,
    0.0f, 100.0f,
    90.0f,
    0x2027};

const MotorProtocolSpec kUnknownSpec{};
}

MotorModel MotorModels::fromString(const QString& text)
{
    const QString normalized = text.trimmed().toUpper();
    if (normalized == QStringLiteral("RS03"))
    {
        return MotorModel::RS03;
    }
    if (normalized == QStringLiteral("RS04"))
    {
        return MotorModel::RS04;
    }
    if (normalized == QStringLiteral("AK80"))
    {
        return MotorModel::AK80;
    }
    if (normalized == QStringLiteral("NONE"))
    {
        return MotorModel::None;
    }
    return MotorModel::Unknown;
}

QString MotorModels::toString(const MotorModel model)
{
    switch (model)
    {
    case MotorModel::RS03:
        return QStringLiteral("RS03");
    case MotorModel::RS04:
        return QStringLiteral("RS04");
    case MotorModel::AK80:
        return QStringLiteral("AK80");
    case MotorModel::None:
        return QStringLiteral("NONE");
    case MotorModel::Unknown:
    default:
        return QStringLiteral("UNKNOWN");
    }
}

bool MotorModels::isRobStride(const MotorModel model)
{
    return model == MotorModel::RS03 || model == MotorModel::RS04;
}

const MotorProtocolSpec& MotorModels::protocolSpec(const MotorModel model)
{
    switch (model)
    {
    case MotorModel::RS03:
        return kRS03Spec;
    case MotorModel::RS04:
        return kRS04Spec;
    default:
        return kUnknownSpec;
    }
}
