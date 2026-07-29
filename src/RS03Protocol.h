#pragma once

#include <QByteArray>
#include <QString>
#include <cstdint>

#include "controlcan.h"

enum class RS03ProtocolType : int
{
    Unknown = -1,
    Private = 0,
    Canopen = 1,
    Mit = 2
};

enum class RS03MitRunMode : uint8_t
{
    Mit = 0,
    Position = 1,
    Velocity = 2
};

namespace RS03Protocol
{
QString protocolName(RS03ProtocolType protocol);
QString protocolNameFromStoredValue(int value);
QString frameToString(const VCI_CAN_OBJ& frame);
QString uidToHex(const VCI_CAN_OBJ& frame);

VCI_CAN_OBJ makePrivateReadParameterFrame(int motorId, int hostId, uint16_t index);
VCI_CAN_OBJ makeMitReadParameterFrame(int motorId, uint16_t index);
VCI_CAN_OBJ makePrivateWriteParameterFrame(
    int motorId,
    int hostId,
    uint16_t index,
    const QByteArray& payload);
VCI_CAN_OBJ makeMitWriteParameterFrame(
    int motorId,
    uint16_t index,
    const QByteArray& payload);
VCI_CAN_OBJ makePrivateSaveParametersFrame(int motorId, int hostId);
VCI_CAN_OBJ makeMitSaveParametersFrame(int motorId);

VCI_CAN_OBJ makePrivateStopFrame(int motorId, int hostId);
VCI_CAN_OBJ makeMitStopFrame(int motorId);
VCI_CAN_OBJ makeMitSetRunModeFrame(int motorId, RS03MitRunMode mode);
VCI_CAN_OBJ makePrivateSetMechanicalZeroFrame(int motorId, int hostId);
VCI_CAN_OBJ makeMitSetMechanicalZeroFrame(int motorId);
VCI_CAN_OBJ makePrivateSwitchProtocolFrame(int motorId, int hostId, RS03ProtocolType target);
VCI_CAN_OBJ makeMitSwitchProtocolFrame(int motorId, RS03ProtocolType target);

bool decodePrivateReadParameterReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId,
    uint16_t expectedIndex,
    BYTE outputPayload[4],
    int* responseStatus = nullptr);

bool decodeMitReadParameterReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId,
    uint16_t expectedIndex,
    BYTE outputPayload[4]);

bool isPrivateFeedbackReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId);

bool isMitStatusOrFeedbackReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId);

bool isMitWriteParameterAck(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId,
    uint16_t expectedIndex,
    const QByteArray& expectedPayload);

bool isPrivateSwitchAck(
    const VCI_CAN_OBJ& frame,
    int motorId);

bool isMitUidAck(
    const VCI_CAN_OBJ& frame,
    int motorId,
    const VCI_CAN_OBJ& command);

bool isMitSwitchAck(
    const VCI_CAN_OBJ& frame,
    int motorId,
    RS03ProtocolType target);
}
