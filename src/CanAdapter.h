#pragma once

#include <QHash>
#include <QSet>
#include <QString>
#include <QVector>

#include "CanConfig.h"
#include "controlcan.h"

struct CanDeviceInfo
{
    int runtimeIndex = -1;
    QString serialNumber;
    QString hardwareType;
    int channelCount = 0;
};

class CanAdapter
{
public:
    CanAdapter() = default;
    ~CanAdapter();

    QVector<CanDeviceInfo> enumerateDevices(QString* error = nullptr) const;

    bool open(const CanConfig& config, QString* error = nullptr);
    void close();
    bool isOpen() const;

    bool transmit(int logicalChannel, const VCI_CAN_OBJ& frame, QString* error = nullptr);
    QVector<VCI_CAN_OBJ> receive(
        int logicalChannel,
        int maxFrames,
        QString* error = nullptr);

    void drain(int logicalChannel, int maxFrames = 512);

private:
    struct PhysicalChannel
    {
        int deviceIndex = -1;
        int canIndex = -1;
    };

    bool resolveLogicalChannel(int logicalChannel, PhysicalChannel* out, QString* error) const;
    void closeOpenedDevices();

    CanConfig config_;
    QVector<PhysicalChannel> logicalMap_;
    QVector<int> openedDeviceIndices_;
    bool open_ = false;
};
