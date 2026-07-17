#pragma once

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

namespace RS03Protocol
{
constexpr uint16_t kProtocolParameterIndex = 0x2025;

QString protocolName(RS03ProtocolType protocol);
QString protocolNameFromStoredValue(int value);
QString frameToString(const VCI_CAN_OBJ& frame);
QString uidToHex(const VCI_CAN_OBJ& frame);

VCI_CAN_OBJ makePrivateReadProtocolFrame(int motorId, int hostId);
VCI_CAN_OBJ makeMitReadProtocolFrame(int motorId);
VCI_CAN_OBJ makePrivateStopFrame(int motorId, int hostId);
VCI_CAN_OBJ makeMitStopFrame(int motorId);
VCI_CAN_OBJ makePrivateSwitchProtocolFrame(int motorId, int hostId, RS03ProtocolType target);
VCI_CAN_OBJ makeMitSwitchProtocolFrame(int motorId, RS03ProtocolType target);

bool decodePrivateReadProtocolReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId,
    int* storedProtocol);

bool decodeMitReadProtocolReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int* storedProtocol);


bool isPrivateFeedbackReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId);

bool isMitStatusOrFeedbackReply(
    const VCI_CAN_OBJ& frame,
    int motorId,
    int hostId);

bool isPrivateSwitchAck(
    const VCI_CAN_OBJ& frame,
    int motorId);

bool isMitSwitchAck(
    const VCI_CAN_OBJ& frame,
    int motorId,
    RS03ProtocolType target);
}
