#include "MainWindow.h"

#include "BatchGainWindow.h"
#include "CanConfig.h"
#include "CanWorker.h"
#include "ParameterWindow.h"
#include "RS03Protocol.h"

#include <QCheckBox>
#include <QDateTime>
#include <QFile>
#include <QFileDialog>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QTableWidget>
#include <QStringList>
#include <QTextStream>
#include <QVBoxLayout>

#include <algorithm>

namespace
{
enum TableColumn
{
    ColumnSelect = 0,
    ColumnId,
    ColumnChannel,
    ColumnOnline,
    ColumnActiveProtocol,
    ColumnStoredProtocol,
    ColumnDetection,
    ColumnPending,
    ColumnResult,
    ColumnSetZero,
    ColumnParameters,
    ColumnUid,
    ColumnCount
};

QTableWidgetItem* MakeReadOnlyItem(const QString& text = QString())
{
    auto* item = new QTableWidgetItem(text);
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    return item;
}
}

MainWindow::MainWindow(const QString& initialConfigPath, QWidget* parent)
    : QMainWindow(parent),
      initialConfigPath_(initialConfigPath)
{
    buildUi();

    worker_ = new CanWorker;
    worker_->moveToThread(&workerThread_);
    connect(&workerThread_, &QThread::finished, worker_, &QObject::deleteLater);

    connect(worker_, &CanWorker::configLoaded, this, &MainWindow::onConfigLoaded);
    connect(worker_, &CanWorker::deviceSummary, deviceLabel_, &QLabel::setText);
    connect(worker_, &CanWorker::connectionChanged, this, &MainWindow::onConnectionChanged);
    connect(worker_, &CanWorker::busyChanged, this, &MainWindow::onBusyChanged);
    connect(worker_, &CanWorker::progressChanged, this, &MainWindow::onProgressChanged);
    connect(worker_, &CanWorker::motorUpdated, this, &MainWindow::onMotorUpdated);
    connect(worker_, &CanWorker::logMessage, this, &MainWindow::appendLog);
    connect(worker_, &CanWorker::operationFinished, this, &MainWindow::showOperationFinished);

    workerThread_.start();

    configPathEdit_->setText(initialConfigPath_);
    populateRowsFromConfig();
    loadConfig();
}

MainWindow::~MainWindow()
{
    const QList<QPointer<ParameterWindow>> windows = parameterWindows_.values();
    for (const QPointer<ParameterWindow>& window : windows)
    {
        if (!window.isNull())
        {
            window->close();
        }
    }

    if (worker_ != nullptr && workerThread_.isRunning())
    {
        QMetaObject::invokeMethod(worker_, "closeCan", Qt::BlockingQueuedConnection);
    }
    workerThread_.quit();
    workerThread_.wait();
}

void MainWindow::buildUi()
{
    setWindowTitle(QStringLiteral("RS03 协议转换、单电机置零与双协议参数工具 v1.7"));
    resize(1440, 860);

    auto* central = new QWidget(this);
    auto* root = new QVBoxLayout(central);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(10);

    auto* configGroup = new QGroupBox(QStringLiteral("CAN 配置"), central);
    auto* configLayout = new QVBoxLayout(configGroup);

    auto* pathLayout = new QHBoxLayout;
    configPathEdit_ = new QLineEdit(configGroup);
    browseButton_ = new QPushButton(QStringLiteral("选择配置"), configGroup);
    loadConfigButton_ = new QPushButton(QStringLiteral("加载配置"), configGroup);
    pathLayout->addWidget(new QLabel(QStringLiteral("配置文件"), configGroup));
    pathLayout->addWidget(configPathEdit_, 1);
    pathLayout->addWidget(browseButton_);
    pathLayout->addWidget(loadConfigButton_);
    configLayout->addLayout(pathLayout);

    auto* connectionLayout = new QHBoxLayout;
    enumerateButton_ = new QPushButton(QStringLiteral("枚举 CAN 盒"), configGroup);
    openCanButton_ = new QPushButton(QStringLiteral("打开 CAN"), configGroup);
    closeCanButton_ = new QPushButton(QStringLiteral("关闭 CAN"), configGroup);
    connectionLabel_ = new QLabel(QStringLiteral("状态：未连接"), configGroup);
    connectionLabel_->setMinimumWidth(260);
    connectionLayout->addWidget(enumerateButton_);
    connectionLayout->addWidget(openCanButton_);
    connectionLayout->addWidget(closeCanButton_);
    connectionLayout->addWidget(connectionLabel_, 1);
    configLayout->addLayout(connectionLayout);

    deviceLabel_ = new QLabel(QStringLiteral("尚未枚举 CAN 盒。"), configGroup);
    deviceLabel_->setWordWrap(true);
    configLayout->addWidget(deviceLabel_);
    root->addWidget(configGroup);

    auto* operationGroup = new QGroupBox(QStringLiteral("扫描、协议转换、单电机置零与参数访问"), central);
    auto* operationLayout = new QVBoxLayout(operationGroup);

    auto* operationButtons = new QHBoxLayout;
    scanButton_ = new QPushButton(QStringLiteral("扫描 18 个电机"), operationGroup);
    selectAllButton_ = new QPushButton(QStringLiteral("全选"), operationGroup);
    toMitButton_ = new QPushButton(QStringLiteral("选中项转为 MIT"), operationGroup);
    toPrivateButton_ = new QPushButton(QStringLiteral("选中项转为私有协议"), operationGroup);
    batchGainButton_ = new QPushButton(QStringLiteral("批量设置环路增益"), operationGroup);
    exportButton_ = new QPushButton(QStringLiteral("导出 CSV"), operationGroup);
    operationButtons->addWidget(scanButton_);
    operationButtons->addWidget(selectAllButton_);
    operationButtons->addWidget(toMitButton_);
    operationButtons->addWidget(toPrivateButton_);
    operationButtons->addWidget(batchGainButton_);
    operationButtons->addWidget(exportButton_);
    operationButtons->addStretch(1);
    operationLayout->addLayout(operationButtons);

    safetyCheckBox_ = new QCheckBox(
        QStringLiteral("我已确认机器人处于安全状态，电机已卸载或机构已可靠支撑，并允许程序发送停止帧、机械置零帧和协议或参数写入帧。"),
        operationGroup);
    operationLayout->addWidget(safetyCheckBox_);

    auto* safetyNotice = new QLabel(
        QStringLiteral("协议切换写入成功后必须将电机电源完全断电再重新上电。每行的“设当前零位”只作用于该行电机。MIT 置零复用 robot_main 的实机验证顺序，并保留模式切换前后的重复失能步骤。参数读写前也会发送停止帧。"),
        operationGroup);
    safetyNotice->setWordWrap(true);
    operationLayout->addWidget(safetyNotice);

    motorTable_ = new QTableWidget(18, ColumnCount, operationGroup);
    motorTable_->setHorizontalHeaderLabels({
        QStringLiteral("选中"),
        QStringLiteral("电机 ID"),
        QStringLiteral("逻辑通道"),
        QStringLiteral("在线"),
        QStringLiteral("当前活动协议"),
        QStringLiteral("本次写入目标"),
        QStringLiteral("判定方式"),
        QStringLiteral("待重启状态"),
        QStringLiteral("最近结果"),
        QStringLiteral("机械零位"),
        QStringLiteral("参数表"),
        QStringLiteral("MCU UID")});
    motorTable_->verticalHeader()->setVisible(false);
    motorTable_->setAlternatingRowColors(true);
    motorTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    motorTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    motorTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    motorTable_->horizontalHeader()->setSectionResizeMode(ColumnDetection, QHeaderView::Stretch);
    motorTable_->horizontalHeader()->setSectionResizeMode(ColumnPending, QHeaderView::Stretch);
    motorTable_->horizontalHeader()->setSectionResizeMode(ColumnResult, QHeaderView::Stretch);
    motorTable_->setMinimumHeight(390);
    operationLayout->addWidget(motorTable_, 1);

    auto* progressLayout = new QHBoxLayout;
    progressLabel_ = new QLabel(QStringLiteral("空闲"), operationGroup);
    progressBar_ = new QProgressBar(operationGroup);
    progressBar_->setRange(0, 18);
    progressBar_->setValue(0);
    progressLayout->addWidget(progressLabel_);
    progressLayout->addWidget(progressBar_, 1);
    operationLayout->addLayout(progressLayout);
    root->addWidget(operationGroup, 1);

    auto* logGroup = new QGroupBox(QStringLiteral("运行日志"), central);
    auto* logLayout = new QVBoxLayout(logGroup);
    logEdit_ = new QPlainTextEdit(logGroup);
    logEdit_->setReadOnly(true);
    logEdit_->setMaximumBlockCount(10000);
    logEdit_->setMinimumHeight(150);
    logLayout->addWidget(logEdit_);
    root->addWidget(logGroup);

    setCentralWidget(central);

    connect(browseButton_, &QPushButton::clicked, this, &MainWindow::chooseConfigFile);
    connect(loadConfigButton_, &QPushButton::clicked, this, &MainWindow::loadConfig);
    connect(enumerateButton_, &QPushButton::clicked, this, [this]
    {
        QMetaObject::invokeMethod(worker_, "enumerateDevices", Qt::QueuedConnection);
    });
    connect(openCanButton_, &QPushButton::clicked, this, [this]
    {
        QMetaObject::invokeMethod(worker_, "openCan", Qt::QueuedConnection);
    });
    connect(closeCanButton_, &QPushButton::clicked, this, [this]
    {
        QMetaObject::invokeMethod(worker_, "closeCan", Qt::QueuedConnection);
    });
    connect(scanButton_, &QPushButton::clicked, this, &MainWindow::scanAllMotors);
    connect(selectAllButton_, &QPushButton::clicked, this, &MainWindow::selectAllMotors);
    connect(toMitButton_, &QPushButton::clicked, this, &MainWindow::convertToMit);
    connect(toPrivateButton_, &QPushButton::clicked, this, &MainWindow::convertToPrivate);
    connect(batchGainButton_, &QPushButton::clicked, this, &MainWindow::openBatchGainWindow);
    connect(exportButton_, &QPushButton::clicked, this, &MainWindow::exportCsv);
    connect(safetyCheckBox_, &QCheckBox::toggled, this, [this]
    {
        updateControls();
    });

    updateControls();
}

void MainWindow::chooseConfigFile()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("选择 CAN 配置文件"),
        configPathEdit_->text(),
        QStringLiteral("JSON 配置 (*.json);;所有文件 (*)"));
    if (!path.isEmpty())
    {
        configPathEdit_->setText(path);
    }
}

void MainWindow::loadConfig()
{
    const QString path = configPathEdit_->text().trimmed();
    if (path.isEmpty())
    {
        QMessageBox::warning(this, QStringLiteral("配置错误"), QStringLiteral("请选择配置文件。"));
        return;
    }

    CanConfig check;
    QString error;
    if (!CanConfig::loadFromFile(path, &check, &error))
    {
        onConfigLoaded(false, error);
        return;
    }

    configReady_ = false;
    updateControls();
    populateRowsFromConfig();
    QMetaObject::invokeMethod(
        worker_,
        "loadConfig",
        Qt::QueuedConnection,
        Q_ARG(QString, path));
}

void MainWindow::populateRowsFromConfig()
{
    CanConfig config;
    QString error;
    const bool loaded = CanConfig::loadFromFile(configPathEdit_->text().trimmed(), &config, &error);

    for (int row = 0; row < 18; ++row)
    {
        const int id = row + 1;
        auto* check = new QTableWidgetItem;
        check->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
        check->setCheckState(Qt::Unchecked);
        motorTable_->setItem(row, ColumnSelect, check);
        motorTable_->setItem(row, ColumnId, MakeReadOnlyItem(QString::number(id)));

        QString channel = QStringLiteral("-");
        if (loaded)
        {
            const int logical = config.logicalChannelForMotor(id);
            channel = logical >= 0
                ? QStringLiteral("%1 (%2)").arg(config.logicalChannelName(logical)).arg(logical)
                : QStringLiteral("未配置");
        }
        motorTable_->setItem(row, ColumnChannel, MakeReadOnlyItem(channel));
        motorTable_->setItem(row, ColumnOnline, MakeReadOnlyItem(QStringLiteral("未知")));
        motorTable_->setItem(row, ColumnActiveProtocol, MakeReadOnlyItem(QStringLiteral("未知")));
        motorTable_->setItem(row, ColumnStoredProtocol, MakeReadOnlyItem(QStringLiteral("-")));
        motorTable_->setItem(row, ColumnDetection, MakeReadOnlyItem());
        motorTable_->setItem(row, ColumnPending, MakeReadOnlyItem());
        motorTable_->setItem(row, ColumnResult, MakeReadOnlyItem());
        motorTable_->setItem(row, ColumnUid, MakeReadOnlyItem());

        auto* zeroButton = new QPushButton(QStringLiteral("设当前零位"), motorTable_);
        zeroButton->setProperty("motorId", id);
        connect(zeroButton, &QPushButton::clicked, this, [this, zeroButton]
        {
            setMotorMechanicalZero(zeroButton->property("motorId").toInt());
        });
        motorTable_->setCellWidget(row, ColumnSetZero, zeroButton);

        auto* parameterButton = new QPushButton(QStringLiteral("参数表"), motorTable_);
        parameterButton->setProperty("motorId", id);
        connect(parameterButton, &QPushButton::clicked, this, [this, parameterButton]
        {
            openParameterWindow(parameterButton->property("motorId").toInt());
        });
        motorTable_->setCellWidget(row, ColumnParameters, parameterButton);
    }
    allSelected_ = false;
    selectAllButton_->setText(QStringLiteral("全选"));
    updateControls();
}

void MainWindow::selectAllMotors()
{
    allSelected_ = !allSelected_;
    for (int row = 0; row < motorTable_->rowCount(); ++row)
    {
        QTableWidgetItem* item = motorTable_->item(row, ColumnSelect);
        if (item != nullptr)
        {
            item->setCheckState(allSelected_ ? Qt::Checked : Qt::Unchecked);
        }
    }
    selectAllButton_->setText(allSelected_ ? QStringLiteral("取消全选") : QStringLiteral("全选"));
}

void MainWindow::scanAllMotors()
{
    QMetaObject::invokeMethod(worker_, "scanAll", Qt::QueuedConnection);
}

QString MainWindow::selectedMotorIdsCsv() const
{
    QStringList ids;
    for (int row = 0; row < motorTable_->rowCount(); ++row)
    {
        const QTableWidgetItem* check = motorTable_->item(row, ColumnSelect);
        const QTableWidgetItem* idItem = motorTable_->item(row, ColumnId);
        if (check != nullptr && idItem != nullptr && check->checkState() == Qt::Checked)
        {
            ids.push_back(idItem->text());
        }
    }
    return ids.join(QLatin1Char(','));
}

bool MainWindow::confirmConversion(const QString& targetName)
{
    if (!safetyCheckBox_->isChecked())
    {
        QMessageBox::warning(
            this,
            QStringLiteral("安全确认未完成"),
            QStringLiteral("请先勾选安全确认。协议转换前必须保证机器人机构可靠支撑，电机不在运行。"));
        return false;
    }

    const QString ids = selectedMotorIdsCsv();
    if (ids.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("未选择电机"), QStringLiteral("请至少选择一台电机。"));
        return false;
    }

    const QMessageBox::StandardButton result = QMessageBox::warning(
        this,
        QStringLiteral("确认批量协议转换"),
        QStringLiteral("将对电机 ID [%1] 发送停止帧，并写入目标协议 %2。\n\n"
                       "写入成功后必须完全断开电机电源，再重新上电。未重启前，当前活动协议不会改变。\n\n"
                       "是否继续？")
            .arg(ids, targetName),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);

    return result == QMessageBox::Yes;
}

void MainWindow::startConversion(const int targetProtocol, const QString& targetName)
{
    if (!confirmConversion(targetName))
    {
        return;
    }

    QMetaObject::invokeMethod(
        worker_,
        "convertSelected",
        Qt::QueuedConnection,
        Q_ARG(QString, selectedMotorIdsCsv()),
        Q_ARG(int, targetProtocol));
}

void MainWindow::convertToMit()
{
    startConversion(static_cast<int>(RS03ProtocolType::Mit), QStringLiteral("MIT"));
}

void MainWindow::convertToPrivate()
{
    startConversion(static_cast<int>(RS03ProtocolType::Private), QStringLiteral("私有协议"));
}

void MainWindow::setMotorMechanicalZero(const int motorId)
{
    if (motorId < 1 || motorId > 18)
    {
        return;
    }
    if (!safetyCheckBox_->isChecked())
    {
        QMessageBox::warning(
            this,
            QStringLiteral("安全确认未完成"),
            QStringLiteral("请先勾选安全确认。设置机械零位前必须卸载电机或可靠支撑机器人机构。"));
        return;
    }

    const QMessageBox::StandardButton result = QMessageBox::warning(
        this,
        QStringLiteral("确认设置单个电机机械零位"),
        QStringLiteral(
            "将只操作电机 ID %1，并把它的当前位置永久写为机械零位。\n\n"
            "程序会自动识别当前协议。MIT 协议将按 robot_main 的实际内部顺序执行：首次失能、切到 MIT 运控、再次失能、写入零位、切回位控前失能、切回伺服位控、最终失能。该流程不读写 0x7005，也不等待指令15参数回显。\n\n"
            "请确认电机已经卸载，或机器人机构已可靠支撑。是否继续？")
            .arg(motorId),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);
    if (result != QMessageBox::Yes)
    {
        return;
    }

    QMetaObject::invokeMethod(
        worker_,
        "setMotorMechanicalZero",
        Qt::QueuedConnection,
        Q_ARG(int, motorId));
}

void MainWindow::openParameterWindow(const int motorId)
{
    if (motorId < 1 || motorId > 18)
    {
        return;
    }

    QPointer<ParameterWindow> existing = parameterWindows_.value(motorId);
    if (!existing.isNull())
    {
        existing->show();
        existing->raise();
        existing->activateWindow();
        return;
    }

    auto* window = new ParameterWindow(motorId, this);
    parameterWindows_.insert(motorId, window);

    const int row = rowForMotorId(motorId);
    if (row >= 0)
    {
        const QTableWidgetItem* protocolItem = motorTable_->item(row, ColumnActiveProtocol);
        window->setInitialProtocolText(protocolItem == nullptr ? QStringLiteral("未知") : protocolItem->text());
    }
    window->setCanAvailable(canOpen_);
    window->setExternalBusy(busy_);

    connect(window, &ParameterWindow::readRequested, this,
            [this](const int id, const QString& indexes)
            {
                QMetaObject::invokeMethod(
                    worker_,
                    "readMotorParameters",
                    Qt::QueuedConnection,
                    Q_ARG(int, id),
                    Q_ARG(QString, indexes));
            });
    connect(window, &ParameterWindow::writeRequested, this,
            [this](const int id, const int index, const QString& value, const bool saveAfter)
            {
                QMetaObject::invokeMethod(
                    worker_,
                    "writeMotorParameter",
                    Qt::QueuedConnection,
                    Q_ARG(int, id),
                    Q_ARG(int, index),
                    Q_ARG(QString, value),
                    Q_ARG(bool, saveAfter));
            });
    connect(window, &ParameterWindow::saveRequested, this,
            [this](const int id)
            {
                QMetaObject::invokeMethod(
                    worker_,
                    "saveMotorParameters",
                    Qt::QueuedConnection,
                    Q_ARG(int, id));
            });

    connect(worker_, &CanWorker::parameterSessionStarted,
            window, &ParameterWindow::onParameterSessionStarted);
    connect(worker_, &CanWorker::parameterReadResult,
            window, &ParameterWindow::onParameterReadResult);
    connect(worker_, &CanWorker::parameterWriteResult,
            window, &ParameterWindow::onParameterWriteResult);
    connect(worker_, &CanWorker::parameterSessionFinished,
            window, &ParameterWindow::onParameterSessionFinished);

    connect(window, &QObject::destroyed, this, [this, motorId]
    {
        parameterWindows_.remove(motorId);
    });

    window->show();
}

void MainWindow::openBatchGainWindow()
{
    if (!batchGainWindow_.isNull())
    {
        batchGainWindow_->show();
        batchGainWindow_->raise();
        batchGainWindow_->activateWindow();
        return;
    }

    QList<int> onlineIds;
    for (int row = 0; row < motorTable_->rowCount(); ++row)
    {
        const QTableWidgetItem* online = motorTable_->item(row, ColumnOnline);
        const QTableWidgetItem* id = motorTable_->item(row, ColumnId);
        if (online != nullptr && id != nullptr && online->text() == QStringLiteral("在线"))
        {
            onlineIds.push_back(id->text().toInt());
        }
    }
    if (onlineIds.isEmpty())
    {
        QMessageBox::information(
            this,
            QStringLiteral("没有在线电机"),
            QStringLiteral("请先打开 CAN 并扫描电机，再执行批量环路增益设置。"));
        return;
    }

    auto* window = new BatchGainWindow(onlineIds, this);
    batchGainWindow_ = window;
    window->setExternalBusy(busy_);
    connect(window, &BatchGainWindow::batchRequested, this,
            [this](const QString& ids, const QString& curKp, const QString& locKp, const QString& spdKp, const QString& spdKi, const bool save)
            {
                QMetaObject::invokeMethod(
                    worker_,
                    "writeBatchLoopGains",
                    Qt::QueuedConnection,
                    Q_ARG(QString, ids),
                    Q_ARG(QString, curKp),
                    Q_ARG(QString, locKp),
                    Q_ARG(QString, spdKp),
                    Q_ARG(QString, spdKi),
                    Q_ARG(bool, save));
            });
    connect(worker_, &CanWorker::batchGainMotorResult,
            window, &BatchGainWindow::onMotorResult);
    connect(worker_, &CanWorker::batchGainFinished,
            window, &BatchGainWindow::onBatchFinished);
    connect(window, &QObject::destroyed, this, [this]
    {
        batchGainWindow_.clear();
    });
    window->show();
}

void MainWindow::onConfigLoaded(const bool ok, const QString& message)
{
    configReady_ = ok;
    appendLog(message);
    if (!ok)
    {
        QMessageBox::critical(this, QStringLiteral("配置加载失败"), message);
    }
    updateControls();
}

void MainWindow::onConnectionChanged(const bool open, const QString& message)
{
    canOpen_ = open;
    connectionLabel_->setText(open
        ? QStringLiteral("状态：已连接。%1").arg(message)
        : QStringLiteral("状态：未连接。%1").arg(message));
    appendLog(message);
    updateControls();
}

void MainWindow::onBusyChanged(const bool busy)
{
    busy_ = busy;
    updateControls();
}

void MainWindow::onProgressChanged(const int completed, const int total, const QString& text)
{
    progressBar_->setRange(0, std::max(1, total));
    progressBar_->setValue(completed);
    progressLabel_->setText(text);
}

int MainWindow::rowForMotorId(const int motorId) const
{
    const int row = motorId - 1;
    return row >= 0 && row < motorTable_->rowCount() ? row : -1;
}

void MainWindow::onMotorUpdated(
    const int motorId,
    const int logicalChannel,
    const bool online,
    const QString& activeProtocol,
    const QString& storedProtocol,
    const QString& detectionMethod,
    const QString& pendingText,
    const QString& resultText,
    const QString& uid)
{
    const int row = rowForMotorId(motorId);
    if (row < 0)
    {
        return;
    }

    if (logicalChannel >= 0)
    {
        QTableWidgetItem* channelItem = motorTable_->item(row, ColumnChannel);
        if (channelItem != nullptr && !channelItem->text().contains(QLatin1Char('(')))
        {
            channelItem->setText(QStringLiteral("CAN%1 (%1)").arg(logicalChannel));
        }
    }

    motorTable_->item(row, ColumnOnline)->setText(online ? QStringLiteral("在线") : QStringLiteral("离线"));
    motorTable_->item(row, ColumnActiveProtocol)->setText(activeProtocol);
    motorTable_->item(row, ColumnStoredProtocol)->setText(storedProtocol);
    motorTable_->item(row, ColumnDetection)->setText(detectionMethod);
    motorTable_->item(row, ColumnPending)->setText(pendingText);
    motorTable_->item(row, ColumnResult)->setText(resultText);
    motorTable_->item(row, ColumnUid)->setText(uid);

    QPointer<ParameterWindow> window = parameterWindows_.value(motorId);
    if (!window.isNull())
    {
        window->setInitialProtocolText(activeProtocol);
    }
}

void MainWindow::appendLog(const QString& message)
{
    const QString timestamp = QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz"));
    logEdit_->appendPlainText(QStringLiteral("[%1] %2").arg(timestamp, message));
}

void MainWindow::showOperationFinished(const QString& message)
{
    progressLabel_->setText(QStringLiteral("操作完成"));
    appendLog(message);
}

void MainWindow::updateParameterWindows()
{
    for (auto it = parameterWindows_.begin(); it != parameterWindows_.end(); ++it)
    {
        if (!it.value().isNull())
        {
            it.value()->setCanAvailable(canOpen_);
            it.value()->setExternalBusy(busy_);
        }
    }
}

void MainWindow::updateControls()
{
    browseButton_->setEnabled(!busy_);
    loadConfigButton_->setEnabled(!busy_);
    enumerateButton_->setEnabled(!busy_);
    openCanButton_->setEnabled(!busy_ && configReady_ && !canOpen_);
    closeCanButton_->setEnabled(!busy_ && canOpen_);
    scanButton_->setEnabled(!busy_ && canOpen_);
    selectAllButton_->setEnabled(!busy_);
    toMitButton_->setEnabled(!busy_ && canOpen_ && safetyCheckBox_->isChecked());
    toPrivateButton_->setEnabled(!busy_ && canOpen_ && safetyCheckBox_->isChecked());
    exportButton_->setEnabled(!busy_);
    batchGainButton_->setEnabled(!busy_ && canOpen_);

    if (!batchGainWindow_.isNull())
    {
        batchGainWindow_->setExternalBusy(busy_);
    }

    for (int row = 0; row < motorTable_->rowCount(); ++row)
    {
        if (auto* zeroButton = qobject_cast<QPushButton*>(motorTable_->cellWidget(row, ColumnSetZero)))
        {
            zeroButton->setEnabled(!busy_ && canOpen_ && safetyCheckBox_->isChecked());
        }
        if (auto* parameterButton = qobject_cast<QPushButton*>(motorTable_->cellWidget(row, ColumnParameters)))
        {
            parameterButton->setEnabled(!busy_ && canOpen_);
        }
    }
    updateParameterWindows();
}

QString MainWindow::csvEscape(const QString& text)
{
    QString escaped = text;
    escaped.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return QStringLiteral("\"%1\"").arg(escaped);
}

void MainWindow::exportCsv()
{
    const QString defaultName = QStringLiteral("rs03_protocol_scan_%1.csv")
                                    .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("导出扫描结果"),
        defaultName,
        QStringLiteral("CSV 文件 (*.csv)"));
    if (path.isEmpty())
    {
        return;
    }

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        QMessageBox::critical(this, QStringLiteral("导出失败"), QStringLiteral("无法写入文件：%1").arg(path));
        return;
    }

    QTextStream stream(&file);
    stream.setCodec("UTF-8");
    stream << "motor_id,logical_channel,online,active_protocol,session_target_protocol,detection,pending,result,mcu_uid\n";

    for (int row = 0; row < motorTable_->rowCount(); ++row)
    {
        QStringList values;
        for (const int column : {
                 ColumnId,
                 ColumnChannel,
                 ColumnOnline,
                 ColumnActiveProtocol,
                 ColumnStoredProtocol,
                 ColumnDetection,
                 ColumnPending,
                 ColumnResult,
                 ColumnUid})
        {
            const QTableWidgetItem* item = motorTable_->item(row, column);
            values.push_back(csvEscape(item == nullptr ? QString() : item->text()));
        }
        stream << values.join(QLatin1Char(',')) << '\n';
    }

    appendLog(QStringLiteral("扫描结果已导出：%1").arg(path));
}
