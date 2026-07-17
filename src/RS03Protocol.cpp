#include "RS03Protocol.h"

#include <QStringList>

namespace
{
VCI_CAN_OBJ MakeBaseFrame(const bool extended, const uint32_t id)
{
    VCI_CAN_OBJ frame{};
    frame.ID = id;
    frame.SendType = 0;
    frame.RemoteFlag = 0;
    frame.ExternFlag = extended ? 1 : 0;
    frame.DataLen = 8;
    return frame;
}

bool IsValidTarget(const RS03ProtocolType target)
{
    return target == RS03ProtocolType::Private ||
           target == RS03ProtocolType::Mit ||
           target == RS03ProtocolType::Canopen;
}
}

QString RS03Protocol::protocolName(const RS03ProtocolType protocol)
{
    switch (protocol)
    {
    case RS03ProtocolType::Private:
        return QStringLiteral("私有协议");
    case RS03ProtocolType::Canopen:
        return QStringLiteral("CANopen");
    case RS03ProtocolType::Mit:
        return QStringLiteral("MIT");
    case RS03ProtocolType::Unknown:
    default:
        return QStringLiteral("未知");
    }
}

QString RS03Protocol::protocolNameFromStoredValue(const int value)
{
    return protocolName(static_cast<RS03ProtocolType>(value));
}

QString RS03Protocol::frameToString(const VCI_CAN_OBJ& frame)
{
    QStringList bytes;
    for (int i = 0; i < frame.DataLen && i < 8; ++i)
    {
        bytes.push_back(QStringLiteral("%1")
                            .arg(frame.Data[i], 2, 16, QLatin1Char('0'))
                            .toUpper());
    }

    return QStringLiteral("%1 ID=0x%2 DLC=%3 DATA=%4")
        .arg(frame.ExternFlag ? QStringLiteral("EXT") : QStringLiteral("STD"))
        .arg(frame.ID, frame.ExternFlag ? 8 : 3, 16, QLatin1Char('0'))
        .arg(frame.DataLen)
        .arg(bytes.join(QLatin1Char(' ')))
        .toUpper();
}

QString RS03Protocol::uidToHex(const VCI_CAN_OBJ& frame)
{
    QString result;
    for (int i = 0; i < 8; ++i)
    {
        result += QStringLiteral("%1")
                      .arg(frame.Data[i], 2, 16, QLatin1Char('0'))
                      .toUpper();
    }
    return result;
}

VCI_CAN_OBJ RS03Protocol::makePrivateReadProtocolFrame(const int motorId, const int hostId)
{
    const uint32_t id = (0x11u << 24) |
                        ((static_cast<uint32_t>(hostId) & 0xFFu) << 8) |
                        (static_cast<uint32_t>(motorId) & 0xFFu);
    VCI_CAN_OBJ frame = MakeBaseFrame(true, id);
    frame.Data[0] = static_cast<BYTE>(kProtocolParameterIndex & 0xFFu);
    frame.Data[1] = static_cast<BYTE>((kProtocolParameterIndex >> 8) & 0xFFu);
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makeMitReadProtocolFrame(const int motorId)
{
    const uint32_t id = (0x03u << 8) |
                        (static_cast<uint32_t>(motorId) & 0xFFu);
    VCI_CAN_OBJ frame = MakeBaseFrame(false, id);
    frame.Data[0] = static_cast<BYTE>(kProtocolParameterIndex & 0xFFu);
    frame.Data[1] = static_cast<BYTE>((kProtocolParameterIndex >> 8) & 0xFFu);
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makePrivateStopFrame(const int motorId, const int hostId)
{
    const uint32_t id = (0x04u << 24) |
                        ((static_cast<uint32_t>(hostId) & 0xFFu) << 8) |
                        (static_cast<uint32_t>(motorId) & 0xFFu);
    return MakeBaseFrame(true, id);
}

VCI_CAN_OBJ RS03Protocol::makeMitStopFrame(const int motorId)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(false, static_cast<uint32_t>(motorId) & 0x7FFu);
    for (int i = 0; i < 7; ++i)
    {
        frame.Data[i] = 0xFF;
    }
    frame.Data[7] = 0xFD;
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makePrivateSwitchProtocolFrame(
    const int motorId,
    const int hostId,
    const RS03ProtocolType target)
{
    const uint32_t id = (0x19u << 24) |
                        ((static_cast<uint32_t>(hostId) & 0xFFu) << 8) |
                        (static_cast<uint32_t>(motorId) & 0xFFu);
    VCI_CAN_OBJ frame = MakeBaseFrame(true, id);
    frame.Data[0] = 0x01;
    frame.Data[1] = 0x02;
    frame.Data[2] = 0x03;
    frame.Data[3] = 0x04;
    frame.Data[4] = 0x05;
    frame.Data[5] = 0x06;
    frame.Data[6] = IsValidTarget(target) ? static_cast<BYTE>(target) : 0x00;
    frame.Data[7] = 0x00;
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makeMitSwitchProtocolFrame(
    const int motorId,
    const RS03ProtocolType target)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(false, static_cast<uint32_t>(motorId) & 0x7FFu);
    for (int i = 0; i < 6; ++i)
    {
        frame.Data[i] = 0xFF;
    }
    frame.Data[6] = IsValidTarget(target) ? static_cast<BYTE>(target) : 0x00;
    frame.Data[7] = 0xFD;
    return frame;
}

bool RS03Protocol::decodePrivateReadProtocolReply(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const int hostId,
    int* storedProtocol)
{
    if (storedProtocol == nullptr || frame.ExternFlag != 1 || frame.DataLen != 8)
    {
        return false;
    }

    const uint8_t communicationType = static_cast<uint8_t>((frame.ID >> 24) & 0x1Fu);
    const uint8_t status = static_cast<uint8_t>((frame.ID >> 16) & 0xFFu);
    const uint8_t responseMotorId = static_cast<uint8_t>((frame.ID >> 8) & 0xFFu);
    const uint8_t responseHostId = static_cast<uint8_t>(frame.ID & 0xFFu);
    const uint16_t index = static_cast<uint16_t>(frame.Data[0]) |
                           (static_cast<uint16_t>(frame.Data[1]) << 8);

    if (communicationType != 0x11 ||
        status != 0x00 ||
        responseMotorId != static_cast<uint8_t>(motorId) ||
        responseHostId != static_cast<uint8_t>(hostId) ||
        index != kProtocolParameterIndex)
    {
        return false;
    }

    *storedProtocol = static_cast<int>(frame.Data[4]);
    return true;
}

bool RS03Protocol::decodeMitReadProtocolReply(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    int* storedProtocol)
{
    if (storedProtocol == nullptr || frame.ExternFlag != 0 || frame.DataLen != 8)
    {
        return false;
    }

    const uint8_t mode = static_cast<uint8_t>((frame.ID >> 8) & 0x07u);
    const uint8_t responseMotorId = static_cast<uint8_t>(frame.ID & 0xFFu);
    const uint16_t index = static_cast<uint16_t>(frame.Data[0]) |
                           (static_cast<uint16_t>(frame.Data[1]) << 8);

    if (mode != 0x03 ||
        responseMotorId != static_cast<uint8_t>(motorId) ||
        index != kProtocolParameterIndex)
    {
        return false;
    }

    *storedProtocol = static_cast<int>(frame.Data[4]);
    return true;
}

bool RS03Protocol::isPrivateFeedbackReply(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const int hostId)
{
    if (frame.ExternFlag != 1 || frame.DataLen != 8)
    {
        return false;
    }

    const uint8_t communicationType = static_cast<uint8_t>((frame.ID >> 24) & 0x1Fu);
    const uint8_t responseMotorId = static_cast<uint8_t>((frame.ID >> 8) & 0xFFu);
    const uint8_t responseHostId = static_cast<uint8_t>(frame.ID & 0xFFu);

    return communicationType == 0x02 &&
           responseMotorId == static_cast<uint8_t>(motorId) &&
           responseHostId == static_cast<uint8_t>(hostId);
}

bool RS03Protocol::isMitStatusOrFeedbackReply(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const int hostId)
{
    return frame.ExternFlag == 0 &&
           frame.DataLen == 8 &&
           frame.ID == static_cast<uint32_t>(hostId) &&
           frame.Data[0] == static_cast<uint8_t>(motorId);
}

bool RS03Protocol::isPrivateSwitchAck(
    const VCI_CAN_OBJ& frame,
    const int motorId)
{
    if (frame.ExternFlag != 1 || frame.DataLen != 8)
    {
        return false;
    }

    const uint8_t communicationType = static_cast<uint8_t>((frame.ID >> 24) & 0x1Fu);
    const uint8_t responseMotorId = static_cast<uint8_t>((frame.ID >> 8) & 0xFFu);
    const uint8_t destination = static_cast<uint8_t>(frame.ID & 0xFFu);

    return communicationType == 0x00 &&
           responseMotorId == static_cast<uint8_t>(motorId) &&
           destination == 0xFE;
}

bool RS03Protocol::isMitSwitchAck(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const RS03ProtocolType target)
{
    if (frame.ExternFlag != 0 ||
        frame.DataLen != 8 ||
        frame.ID != static_cast<uint32_t>(motorId))
    {
        return false;
    }

    const VCI_CAN_OBJ command = makeMitSwitchProtocolFrame(motorId, target);
    for (int i = 0; i < 8; ++i)
    {
        if (frame.Data[i] != command.Data[i])
        {
            return true;
        }
    }

    return false;
}
