#pragma once

#include <QHash>
#include <QString>
#include <QStringList>
#include <QVector>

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

struct CanConfig
{
    int bitrate = 1000000;
    int hostId = 0xFD;
    QStringList deviceSerialNumbers;
    QVector<LogicalChannelConfig> logicalChannels;
    ScanConfig scan;

    QHash<int, int> motorToLogicalChannel;

    bool isValid(QString* error = nullptr) const;
    int logicalChannelForMotor(int motorId) const;
    QString logicalChannelName(int logicalIndex) const;

    static bool loadFromFile(const QString& path, CanConfig* out, QString* error = nullptr);
};
