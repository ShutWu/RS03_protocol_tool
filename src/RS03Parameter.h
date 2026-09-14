#pragma once

#include <QByteArray>
#include <QString>
#include <QVector>
#include <cstdint>

#include "MotorModel.h"
#include "controlcan.h"

enum class RS03ParameterType
{
    UInt8,
    UInt16,
    UInt32,
    Float32
};

enum class RS03ParameterAccess
{
    ReadOnly,
    ReadWrite,
    WriteOnly
};

struct RS03ParameterDefinition
{
    uint16_t index = 0;
    QString name;
    RS03ParameterType type = RS03ParameterType::UInt8;
    RS03ParameterAccess access = RS03ParameterAccess::ReadOnly;
    QString minimum;
    QString maximum;
    QString unit;
    QString remark;

    bool readable() const;
    bool writable() const;
    bool highRisk() const;
};

namespace RS03Parameter
{
const QVector<RS03ParameterDefinition>& all(MotorModel model);
const RS03ParameterDefinition* find(MotorModel model, uint16_t index);

// 兼容旧调用。未提供型号时按 RS03 参数表处理。
const QVector<RS03ParameterDefinition>& all();
const RS03ParameterDefinition* find(uint16_t index);

QString indexText(uint16_t index);
QString typeName(RS03ParameterType type);
QString accessName(RS03ParameterAccess access);
int payloadSize(RS03ParameterType type);

bool encodeValue(
    const RS03ParameterDefinition& definition,
    const QString& text,
    QByteArray* payload,
    QString* normalizedValue,
    QString* error);

QString decodeValue(
    const RS03ParameterDefinition& definition,
    const BYTE* payload,
    int payloadLength = 4);

QString payloadHex(const BYTE* payload, int payloadLength = 4);
}
