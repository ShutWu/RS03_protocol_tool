#pragma once

#include <QHash>
#include <QString>
#include <QStringList>
#include <QVector>

#include "MotorModel.h"

struct RobotConfig
{
    QString sourcePath;
    QString robotId;
    QStringList motorModelSlots;
    QVector<int> logicalDeviceIndices;
    QVector<int> logicalCanIndices;
    QStringList deviceSerialNumbers;
    QHash<int, MotorModel> motorModelsById;

    bool isValid(QString* error = nullptr) const;
    MotorModel motorModelForId(int motorId) const;
    QString summary() const;

    static bool loadFromYaml(const QString& path, RobotConfig* out, QString* error = nullptr);
};
