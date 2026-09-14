#pragma once

#include <QString>
#include <cstdint>

enum class MotorModel : std::uint8_t
{
    Unknown = 0,
    None,
    RS03,
    RS04,
    AK80
};

struct MotorProtocolSpec
{
    float positionMin = -12.57f;
    float positionMax = 12.57f;
    float velocityMin = -20.0f;
    float velocityMax = 20.0f;
    float torqueMin = -60.0f;
    float torqueMax = 60.0f;
    float kpMin = 0.0f;
    float kpMax = 5000.0f;
    float kdMin = 0.0f;
    float kdMax = 100.0f;
    float currentLimitMax = 43.0f;
    std::uint16_t protocolFlagInternalIndex = 0x2025;
};

namespace MotorModels
{
MotorModel fromString(const QString& text);
QString toString(MotorModel model);
bool isRobStride(MotorModel model);
const MotorProtocolSpec& protocolSpec(MotorModel model);
}
