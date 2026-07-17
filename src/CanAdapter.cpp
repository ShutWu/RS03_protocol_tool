#include "CanAdapter.h"

#include <QByteArray>
#include <QMap>

#include <algorithm>
#include <array>

namespace
{
constexpr int kDeviceType = VCI_USBCAN2;
constexpr int kMaxEnumeratedDevices = 50;
constexpr ULONG kDriverError = static_cast<ULONG>(-1);

void SetError(QString* error, const QString& message)
{
    if (error != nullptr)
    {
        *error = message;
    }
}

QString FixedString(const char* data, const int capacity)
{
    int length = 0;
    while (length < capacity && data[length] != '\0')
    {
        ++length;
    }
    return QString::fromLatin1(data, length).trimmed();
}

QString PairKey(const int deviceIndex, const int canIndex)
{
    return QStringLiteral("%1:%2").arg(deviceIndex).arg(canIndex);
}
}

CanAdapter::~CanAdapter()
{
    close();
}

QVector<CanDeviceInfo> CanAdapter::enumerateDevices(QString* error) const
{
    std::array<VCI_BOARD_INFO, kMaxEnumeratedDevices> boardInfos{};
    const DWORD rawCount = VCI_FindUsbDevice2(boardInfos.data());

    if (rawCount == 0 || rawCount == static_cast<DWORD>(-1))
    {
        SetError(error, QStringLiteral("未检测到可用的创芯/ZLG USBCAN2 设备，驱动返回 %1。").arg(rawCount));
        return {};
    }

    if (rawCount > boardInfos.size())
    {
        SetError(error, QStringLiteral("驱动返回的设备数量 %1 超出本程序容量。").arg(rawCount));
        return {};
    }

    QVector<CanDeviceInfo> devices;
    devices.reserve(static_cast<int>(rawCount));
    for (DWORD index = 0; index < rawCount; ++index)
    {
        CanDeviceInfo info;
        info.runtimeIndex = static_cast<int>(index);
        info.serialNumber = FixedString(
            boardInfos[index].str_Serial_Num,
            static_cast<int>(sizeof(boardInfos[index].str_Serial_Num)));
        info.hardwareType = FixedString(
            boardInfos[index].str_hw_Type,
            static_cast<int>(sizeof(boardInfos[index].str_hw_Type)));
        info.channelCount = static_cast<int>(boardInfos[index].can_Num);
        devices.push_back(info);
    }

    return devices;
}

bool CanAdapter::open(const CanConfig& config, QString* error)
{
    close();

    QString validationError;
    if (!config.isValid(&validationError))
    {
        SetError(error, validationError);
        return false;
    }

    QString enumerationError;
    const QVector<CanDeviceInfo> devices = enumerateDevices(&enumerationError);
    if (devices.isEmpty())
    {
        SetError(error, enumerationError);
        return false;
    }

    QMap<QString, int> serialToRuntimeIndex;
    for (const CanDeviceInfo& device : devices)
    {
        if (device.serialNumber.isEmpty())
        {
            SetError(error, QStringLiteral("运行时设备 %1 的序列号为空，无法稳定绑定。").arg(device.runtimeIndex));
            return false;
        }
        if (serialToRuntimeIndex.contains(device.serialNumber))
        {
            SetError(error, QStringLiteral("驱动返回了重复序列号：%1").arg(device.serialNumber));
            return false;
        }
        serialToRuntimeIndex.insert(device.serialNumber, device.runtimeIndex);
    }

    QVector<int> slotToRuntime;
    slotToRuntime.reserve(config.deviceSerialNumbers.size());
    for (int slot = 0; slot < config.deviceSerialNumbers.size(); ++slot)
    {
        const QString serial = config.deviceSerialNumbers.at(slot).trimmed();
        if (!serialToRuntimeIndex.contains(serial))
        {
            SetError(error, QStringLiteral("配置中的 CAN 盒未找到。slot=%1，serial=%2")
                                .arg(slot)
                                .arg(serial));
            return false;
        }
        slotToRuntime.push_back(serialToRuntimeIndex.value(serial));
    }

    QSet<int> uniqueRuntimeDevices;
    logicalMap_.clear();
    logicalMap_.reserve(config.logicalChannels.size());
    for (const LogicalChannelConfig& logical : config.logicalChannels)
    {
        PhysicalChannel physical;
        physical.deviceIndex = slotToRuntime.at(logical.deviceSlot);
        physical.canIndex = logical.canIndex;
        logicalMap_.push_back(physical);
        uniqueRuntimeDevices.insert(physical.deviceIndex);
    }

    for (const int runtimeIndex : uniqueRuntimeDevices)
    {
        const DWORD ret = VCI_OpenDevice(kDeviceType, runtimeIndex, 0);
        if (ret != STATUS_OK)
        {
            SetError(error, QStringLiteral("VCI_OpenDevice 失败。DeviceInd=%1，ret=%2")
                                .arg(runtimeIndex)
                                .arg(ret));
            closeOpenedDevices();
            logicalMap_.clear();
            return false;
        }
        openedDeviceIndices_.push_back(runtimeIndex);
    }

    QSet<QString> initializedChannels;
    VCI_INIT_CONFIG init{};
    init.AccCode = 0;
    init.AccMask = 0xFFFFFFFFu;
    init.Filter = 1;
    init.Mode = 0;
    init.Timing0 = 0x00;
    init.Timing1 = 0x14;

    for (const PhysicalChannel& physical : logicalMap_)
    {
        const QString key = PairKey(physical.deviceIndex, physical.canIndex);
        if (initializedChannels.contains(key))
        {
            continue;
        }

        if (VCI_InitCAN(kDeviceType, physical.deviceIndex, physical.canIndex, &init) != STATUS_OK)
        {
            SetError(error, QStringLiteral("VCI_InitCAN 失败。DeviceInd=%1，CANInd=%2")
                                .arg(physical.deviceIndex)
                                .arg(physical.canIndex));
            closeOpenedDevices();
            logicalMap_.clear();
            return false;
        }

        VCI_ClearBuffer(kDeviceType, physical.deviceIndex, physical.canIndex);

        if (VCI_StartCAN(kDeviceType, physical.deviceIndex, physical.canIndex) != STATUS_OK)
        {
            SetError(error, QStringLiteral("VCI_StartCAN 失败。DeviceInd=%1，CANInd=%2")
                                .arg(physical.deviceIndex)
                                .arg(physical.canIndex));
            closeOpenedDevices();
            logicalMap_.clear();
            return false;
        }

        initializedChannels.insert(key);
    }

    config_ = config;
    open_ = true;
    return true;
}

void CanAdapter::closeOpenedDevices()
{
    for (const int deviceIndex : openedDeviceIndices_)
    {
        for (int canIndex = 0; canIndex < 2; ++canIndex)
        {
            VCI_ResetCAN(kDeviceType, deviceIndex, canIndex);
        }
        VCI_CloseDevice(kDeviceType, deviceIndex);
    }
    openedDeviceIndices_.clear();
}

void CanAdapter::close()
{
    closeOpenedDevices();
    logicalMap_.clear();
    open_ = false;
}

bool CanAdapter::isOpen() const
{
    return open_;
}

bool CanAdapter::resolveLogicalChannel(
    const int logicalChannel,
    PhysicalChannel* out,
    QString* error) const
{
    if (!open_)
    {
        SetError(error, QStringLiteral("CAN 尚未打开。"));
        return false;
    }
    if (out == nullptr)
    {
        SetError(error, QStringLiteral("内部物理通道输出为空。"));
        return false;
    }
    if (logicalChannel < 0 || logicalChannel >= logicalMap_.size())
    {
        SetError(error, QStringLiteral("逻辑 CAN 通道越界：%1").arg(logicalChannel));
        return false;
    }

    *out = logicalMap_.at(logicalChannel);
    return true;
}

bool CanAdapter::transmit(
    const int logicalChannel,
    const VCI_CAN_OBJ& frame,
    QString* error)
{
    PhysicalChannel physical;
    if (!resolveLogicalChannel(logicalChannel, &physical, error))
    {
        return false;
    }

    VCI_CAN_OBJ copy = frame;
    copy.SendType = 0;
    const ULONG ret = VCI_Transmit(
        kDeviceType,
        physical.deviceIndex,
        physical.canIndex,
        &copy,
        1);

    if (ret == kDriverError || ret != 1)
    {
        SetError(error, QStringLiteral("VCI_Transmit 失败。logical=%1，physical=[%2,%3]，ret=%4")
                            .arg(logicalChannel)
                            .arg(physical.deviceIndex)
                            .arg(physical.canIndex)
                            .arg(ret));
        return false;
    }

    return true;
}

QVector<VCI_CAN_OBJ> CanAdapter::receive(
    const int logicalChannel,
    const int maxFrames,
    QString* error)
{
    PhysicalChannel physical;
    if (!resolveLogicalChannel(logicalChannel, &physical, error))
    {
        return {};
    }

    const ULONG pending = VCI_GetReceiveNum(
        kDeviceType,
        physical.deviceIndex,
        physical.canIndex);
    if (pending == kDriverError)
    {
        SetError(error, QStringLiteral("VCI_GetReceiveNum 失败。logical=%1").arg(logicalChannel));
        return {};
    }
    if (pending == 0)
    {
        return {};
    }

    const UINT requested = static_cast<UINT>(
        std::min<ULONG>(pending, static_cast<ULONG>(std::max(1, maxFrames))));
    QVector<VCI_CAN_OBJ> frames(static_cast<int>(requested));

    const ULONG received = VCI_Receive(
        kDeviceType,
        physical.deviceIndex,
        physical.canIndex,
        frames.data(),
        requested,
        0);

    if (received == kDriverError)
    {
        SetError(error, QStringLiteral("VCI_Receive 失败。logical=%1").arg(logicalChannel));
        return {};
    }

    frames.resize(static_cast<int>(received));
    return frames;
}

void CanAdapter::drain(const int logicalChannel, const int maxFrames)
{
    QString ignored;
    int total = 0;
    while (total < maxFrames)
    {
        const QVector<VCI_CAN_OBJ> frames = receive(
            logicalChannel,
            std::min(128, maxFrames - total),
            &ignored);
        if (frames.isEmpty())
        {
            break;
        }
        total += frames.size();
    }
}
