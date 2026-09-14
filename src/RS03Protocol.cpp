#include "RS03Protocol.h"

#include <QStringList>
#include <algorithm>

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

VCI_CAN_OBJ MakeMitSpecialFrame(
    const int motorId,
    const uint8_t commandValue,
    const uint8_t commandCode)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(
        false,
        static_cast<uint32_t>(motorId) & 0x7FFu);
    for (int i = 0; i < 6; ++i)
    {
        frame.Data[i] = 0xFF;
    }
    frame.Data[6] = commandValue;
    frame.Data[7] = commandCode;
    return frame;
}

bool IsValidTarget(const RS03ProtocolType target)
{
    return target == RS03ProtocolType::Private ||
           target == RS03ProtocolType::Mit ||
           target == RS03ProtocolType::Canopen;
}

uint32_t MakePrivateExtendedId(const uint8_t communicationType, const int motorId, const int hostId)
{
    return (static_cast<uint32_t>(communicationType & 0x1Fu) << 24) |
           ((static_cast<uint32_t>(hostId) & 0xFFu) << 8) |
           (static_cast<uint32_t>(motorId) & 0xFFu);
}

void CopyPayloadToData(const QByteArray& payload, BYTE* destination)
{
    if (destination == nullptr)
    {
        return;
    }

    const int count = std::min(4, payload.size());
    for (int i = 0; i < count; ++i)
    {
        destination[i] = static_cast<BYTE>(static_cast<unsigned char>(payload.at(i)));
    }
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

VCI_CAN_OBJ RS03Protocol::makePrivateReadParameterFrame(
    const int motorId,
    const int hostId,
    const uint16_t index)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(true, MakePrivateExtendedId(0x11, motorId, hostId));
    frame.Data[0] = static_cast<BYTE>(index & 0xFFu);
    frame.Data[1] = static_cast<BYTE>((index >> 8) & 0xFFu);
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makeMitReadParameterFrame(const int motorId, const uint16_t index)
{
    const uint32_t id = (0x03u << 8) | (static_cast<uint32_t>(motorId) & 0xFFu);
    VCI_CAN_OBJ frame = MakeBaseFrame(false, id);
    frame.Data[0] = static_cast<BYTE>(index & 0xFFu);
    frame.Data[1] = static_cast<BYTE>((index >> 8) & 0xFFu);
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makePrivateWriteParameterFrame(
    const int motorId,
    const int hostId,
    const uint16_t index,
    const QByteArray& payload)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(true, MakePrivateExtendedId(0x12, motorId, hostId));
    frame.Data[0] = static_cast<BYTE>(index & 0xFFu);
    frame.Data[1] = static_cast<BYTE>((index >> 8) & 0xFFu);
    CopyPayloadToData(payload, &frame.Data[4]);
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makeMitWriteParameterFrame(
    const int motorId,
    const uint16_t index,
    const QByteArray& payload)
{
    const uint32_t id = (0x04u << 8) | (static_cast<uint32_t>(motorId) & 0xFFu);
    VCI_CAN_OBJ frame = MakeBaseFrame(false, id);
    frame.Data[0] = static_cast<BYTE>(index & 0xFFu);
    frame.Data[1] = static_cast<BYTE>((index >> 8) & 0xFFu);
    CopyPayloadToData(payload, &frame.Data[4]);
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makePrivateSaveParametersFrame(const int motorId, const int hostId)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(true, MakePrivateExtendedId(0x16, motorId, hostId));
    for (int i = 0; i < 8; ++i)
    {
        frame.Data[i] = static_cast<BYTE>(i + 1);
    }
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makeMitSaveParametersFrame(const int motorId)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(false, static_cast<uint32_t>(motorId) & 0x7FFu);
    for (int i = 0; i < 7; ++i)
    {
        frame.Data[i] = 0xFF;
    }
    frame.Data[7] = 0xF8;
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makePrivateStopFrame(const int motorId, const int hostId)
{
    return MakeBaseFrame(true, MakePrivateExtendedId(0x04, motorId, hostId));
}

VCI_CAN_OBJ RS03Protocol::makeMitStopFrame(const int motorId)
{
    return MakeMitSpecialFrame(motorId, 0xFF, 0xFD);
}

VCI_CAN_OBJ RS03Protocol::makeMitSetRunModeFrame(
    const int motorId,
    const RS03MitRunMode mode)
{
    return MakeMitSpecialFrame(
        motorId,
        static_cast<uint8_t>(mode),
        0xFC);
}

VCI_CAN_OBJ RS03Protocol::makePrivateSetMechanicalZeroFrame(
    const int motorId,
    const int hostId)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(true, MakePrivateExtendedId(0x06, motorId, hostId));
    frame.Data[0] = 0x01;
    return frame;
}

VCI_CAN_OBJ RS03Protocol::makeMitSetMechanicalZeroFrame(const int motorId)
{
    return MakeMitSpecialFrame(motorId, 0xFF, 0xFE);
}

VCI_CAN_OBJ RS03Protocol::makePrivateSwitchProtocolFrame(
    const int motorId,
    const int hostId,
    const RS03ProtocolType target)
{
    VCI_CAN_OBJ frame = MakeBaseFrame(true, MakePrivateExtendedId(0x19, motorId, hostId));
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

bool RS03Protocol::decodePrivateReadParameterReply(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const int hostId,
    const uint16_t expectedIndex,
    BYTE outputPayload[4],
    int* responseStatus)
{
    if (frame.ExternFlag != 1 || frame.DataLen != 8)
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
        responseMotorId != static_cast<uint8_t>(motorId) ||
        responseHostId != static_cast<uint8_t>(hostId) ||
        index != expectedIndex)
    {
        return false;
    }

    if (responseStatus != nullptr)
    {
        *responseStatus = status;
    }

    if (outputPayload != nullptr)
    {
        for (int i = 0; i < 4; ++i)
        {
            outputPayload[i] = frame.Data[i + 4];
        }
    }
    return true;
}

bool RS03Protocol::decodeMitReadParameterReply(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const int hostId,
    const uint16_t expectedIndex,
    BYTE outputPayload[4])
{
    if (frame.ExternFlag != 0 || frame.DataLen != 8)
    {
        return false;
    }

    const uint16_t index = static_cast<uint16_t>(frame.Data[0]) |
                           (static_cast<uint16_t>(frame.Data[1]) << 8);
    if (index != expectedIndex)
    {
        return false;
    }

    // RS03/RS04 的 MIT 参数读取请求均使用 0x300 + motorId。
    // 已有 RS03 实机固件的应答会发往主机 CAN ID，例如默认主机 ID 0xFD。
    // 两型号说明书均给出模式3参数应答格式，因此同时兼容主机ID和0x300+motorId两种形式。
    const uint32_t manualReplyId =
        (0x03u << 8) | (static_cast<uint32_t>(motorId) & 0xFFu);
    const uint32_t hostReplyId = static_cast<uint32_t>(hostId) & 0x7FFu;
    if (frame.ID != manualReplyId && frame.ID != hostReplyId)
    {
        return false;
    }

    if (outputPayload != nullptr)
    {
        for (int i = 0; i < 4; ++i)
        {
            outputPayload[i] = frame.Data[i + 4];
        }
    }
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

bool RS03Protocol::isMitWriteParameterAck(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const int hostId,
    const uint16_t expectedIndex,
    const QByteArray& expectedPayload)
{
    if (frame.ExternFlag != 0 || frame.DataLen != 8)
    {
        return false;
    }

    const uint16_t index = static_cast<uint16_t>(frame.Data[0]) |
                           (static_cast<uint16_t>(frame.Data[1]) << 8);
    if (index != expectedIndex || frame.Data[2] != 0 || frame.Data[3] != 0)
    {
        return false;
    }

    const uint32_t manualReplyId =
        (0x04u << 8) | (static_cast<uint32_t>(motorId) & 0xFFu);
    const uint32_t hostReplyId = static_cast<uint32_t>(hostId) & 0x7FFu;
    if (frame.ID != manualReplyId && frame.ID != hostReplyId)
    {
        return false;
    }

    // MIT 指令15应答会回显参数索引和写入数据。
    // 对于不足4字节的类型，发送端已将其余字节补0，因此按4字节比较。
    for (int i = 0; i < 4; ++i)
    {
        const BYTE expected = i < expectedPayload.size()
            ? static_cast<BYTE>(static_cast<unsigned char>(expectedPayload.at(i)))
            : static_cast<BYTE>(0);
        if (frame.Data[i + 4] != expected)
        {
            return false;
        }
    }
    return true;
}

bool RS03Protocol::isPrivateSwitchAck(const VCI_CAN_OBJ& frame, const int motorId)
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

bool RS03Protocol::isMitUidAck(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const VCI_CAN_OBJ& command)
{
    if (frame.ExternFlag != 0 ||
        frame.DataLen != 8 ||
        frame.ID != static_cast<uint32_t>(motorId))
    {
        return false;
    }

    // 避免把某些CAN驱动的本地回显误判为电机UID应答。
    for (int i = 0; i < 8; ++i)
    {
        if (frame.Data[i] != command.Data[i])
        {
            return true;
        }
    }
    return false;
}

bool RS03Protocol::isMitSwitchAck(
    const VCI_CAN_OBJ& frame,
    const int motorId,
    const RS03ProtocolType target)
{
    return isMitUidAck(frame, motorId, makeMitSwitchProtocolFrame(motorId, target));
}
