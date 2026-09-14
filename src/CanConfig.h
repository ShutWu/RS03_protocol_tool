#pragma once

#include <QHash>
#include <QString>
#include <QStringList>
#include <QVector>

#include "MotorModel.h"

struct LogicalChannelConfig
{
    QString name;
    int deviceSlot = -1;
    int canIndex = -1;
    QVector<int> motorIds;
};

struct ScanConfig
{
    int replyTimeoutMs = 35;
    int interCommandGapMs = 3;
    int retries = 2;
};

struct ParameterTransactionConfig
{
    int stopReplyTimeoutMs = 150;
    int settleAfterStopMs = 30;
    int parameterReplyTimeoutMs = 250;
    int retryGapMs = 20;
    int retries = 3;
    int maxUnmatchedFrameLogs = 32;
};

struct CanConfig
{
    int bitrate = 1000000;
    int hostId = 0xFD;
    QStringList deviceSerialNumbers;
    QVector<LogicalChannelConfig> logicalChannels;
    ScanConfig scan;
    ParameterTransactionConfig parameterTransaction;

    QString robotId;
    QString robotConfigPath;
    QHash<int, MotorModel> motorModels;
    QHash<int, int> motorToLogicalChannel;

    bool isValid(QString* error = nullptr) const;
    int logicalChannelForMotor(int motorId) const;
    QString logicalChannelName(int logicalIndex) const;
    MotorModel motorModelForMotor(int motorId) const;

    static bool loadFromFile(const QString& path, CanConfig* out, QString* error = nullptr);
    static bool loadFromFiles(
        const QString& toolConfigPath,
        const QString& robotYamlPath,
        CanConfig* out,
        QString* error = nullptr);
};
