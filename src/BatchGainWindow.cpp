#include "BatchGainWindow.h"

#include "RS03Parameter.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSet>
#include <QTableWidget>
#include <QVBoxLayout>

namespace
{
enum Column
{
    ColumnSelect = 0,
    ColumnId,
    ColumnResult,
    ColumnCount
};
}

BatchGainWindow::BatchGainWindow(const QList<int>& onlineMotorIds, QWidget* parent)
    : QDialog(parent)
{
    setAttribute(Qt::WA_DeleteOnClose, true);
    setWindowTitle(QStringLiteral("批量设置电流环/位置环/速度环增益"));
    resize(760, 700);

    auto* root = new QVBoxLayout(this);
    auto* description = new QLabel(
        QStringLiteral("对选中的 RS03/RS04 电机依次读取原值，按机器人 YAML 中的实际型号写入并回读验证 0x7010 cur_kp、0x701E loc_kp、0x701F spd_kp 和 0x7020 spd_ki。四项均成功后，每台电机只保存一次。"),
        this);
    description->setWordWrap(true);
    root->addWidget(description);

    auto* form = new QFormLayout;
    currentKpEdit_ = new QLineEdit(this);
    locationKpEdit_ = new QLineEdit(this);
    speedKpEdit_ = new QLineEdit(this);
    speedKiEdit_ = new QLineEdit(this);
    currentKpEdit_->setPlaceholderText(QStringLiteral("RS03 手册 0.17；RS04 手册 0.05"));
    locationKpEdit_->setPlaceholderText(QStringLiteral("RS03 手册 60；RS04 手册 80"));
    speedKpEdit_->setPlaceholderText(QStringLiteral("例如 6"));
    speedKiEdit_->setPlaceholderText(QStringLiteral("例如 0.02"));
    form->addRow(QStringLiteral("电流环 Kp（0x7010）"), currentKpEdit_);
    form->addRow(QStringLiteral("位置环 Kp（0x701E）"), locationKpEdit_);
    form->addRow(QStringLiteral("速度环 Kp（0x701F）"), speedKpEdit_);
    form->addRow(QStringLiteral("速度环 Ki（0x7020）"), speedKiEdit_);
    root->addLayout(form);

    selectAllCheckBox_ = new QCheckBox(QStringLiteral("选择全部在线电机"), this);
    selectAllCheckBox_->setChecked(true);
    root->addWidget(selectAllCheckBox_);

    table_ = new QTableWidget(onlineMotorIds.size(), ColumnCount, this);
    table_->setHorizontalHeaderLabels({QStringLiteral("选择"), QStringLiteral("电机 ID"), QStringLiteral("执行结果")});
    table_->verticalHeader()->setVisible(false);
    table_->setAlternatingRowColors(true);
    table_->horizontalHeader()->setSectionResizeMode(ColumnSelect, QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setSectionResizeMode(ColumnId, QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setSectionResizeMode(ColumnResult, QHeaderView::Stretch);
    for (int row = 0; row < onlineMotorIds.size(); ++row)
    {
        auto* check = new QTableWidgetItem;
        check->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
        check->setCheckState(Qt::Checked);
        table_->setItem(row, ColumnSelect, check);
        auto* id = new QTableWidgetItem(QString::number(onlineMotorIds.at(row)));
        id->setFlags(id->flags() & ~Qt::ItemIsEditable);
        table_->setItem(row, ColumnId, id);
        auto* result = new QTableWidgetItem(QStringLiteral("等待操作"));
        result->setFlags(result->flags() & ~Qt::ItemIsEditable);
        table_->setItem(row, ColumnResult, result);
    }
    root->addWidget(table_, 1);

    saveCheckBox_ = new QCheckBox(QStringLiteral("四项参数验证成功后立即发送保存命令"), this);
    saveCheckBox_->setChecked(true);
    authorizationCheckBox_ = new QCheckBox(
        QStringLiteral("我确认机构处于安全状态，并允许批量写入高风险环路增益参数"), this);
    root->addWidget(saveCheckBox_);
    root->addWidget(authorizationCheckBox_);

    statusLabel_ = new QLabel(QStringLiteral("等待操作"), this);
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);

    auto* buttons = new QDialogButtonBox(this);
    startButton_ = buttons->addButton(QStringLiteral("开始批量设置"), QDialogButtonBox::AcceptRole);
    retryButton_ = buttons->addButton(QStringLiteral("仅重试失败电机"), QDialogButtonBox::ActionRole);
    retryButton_->setEnabled(false);
    buttons->addButton(QDialogButtonBox::Close);
    root->addWidget(buttons);

    connect(startButton_, &QPushButton::clicked, this, &BatchGainWindow::startBatch);
    connect(retryButton_, &QPushButton::clicked, this, &BatchGainWindow::retryFailed);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::close);
    connect(selectAllCheckBox_, &QCheckBox::toggled, this, &BatchGainWindow::selectAllChanged);
}

void BatchGainWindow::setExternalBusy(const bool busy)
{
    externalBusy_ = busy;
    updateControls();
}

QString BatchGainWindow::selectedMotorIds() const
{
    QStringList ids;
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        if (table_->item(row, ColumnSelect)->checkState() == Qt::Checked)
        {
            ids.push_back(table_->item(row, ColumnId)->text());
        }
    }
    return ids.join(QLatin1Char(','));
}

void BatchGainWindow::startBatch()
{
    const QString ids = selectedMotorIds();
    if (ids.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("未选择电机"), QStringLiteral("请至少选择一台在线电机。"));
        return;
    }
    if (!authorizationCheckBox_->isChecked())
    {
        QMessageBox::warning(this, QStringLiteral("高风险授权未完成"), QStringLiteral("请确认安全状态并勾选高风险参数写入授权。"));
        return;
    }

    const RS03ParameterDefinition* cur = RS03Parameter::find(0x7010);
    const RS03ParameterDefinition* loc = RS03Parameter::find(0x701E);
    const RS03ParameterDefinition* spd = RS03Parameter::find(0x701F);
    const RS03ParameterDefinition* spdKi = RS03Parameter::find(0x7020);
    QByteArray payload;
    QString normalizedCur;
    QString normalizedLoc;
    QString normalizedSpd;
    QString normalizedSpdKi;
    QString error;
    if (cur == nullptr || !RS03Parameter::encodeValue(*cur, currentKpEdit_->text(), &payload, &normalizedCur, &error))
    {
        QMessageBox::warning(this, QStringLiteral("电流环 Kp 无效"), error);
        return;
    }
    if (loc == nullptr || !RS03Parameter::encodeValue(*loc, locationKpEdit_->text(), &payload, &normalizedLoc, &error))
    {
        QMessageBox::warning(this, QStringLiteral("位置环 Kp 无效"), error);
        return;
    }
    if (spd == nullptr || !RS03Parameter::encodeValue(*spd, speedKpEdit_->text(), &payload, &normalizedSpd, &error))
    {
        QMessageBox::warning(this, QStringLiteral("速度环 Kp 无效"), error);
        return;
    }
    if (spdKi == nullptr || !RS03Parameter::encodeValue(*spdKi, speedKiEdit_->text(), &payload, &normalizedSpdKi, &error))
    {
        QMessageBox::warning(this, QStringLiteral("速度环 Ki 无效"), error);
        return;
    }

    const QString prompt = QStringLiteral(
        "将依次停止并操作电机 ID [%1]。\n\n电流环 Kp：%2\n位置环 Kp：%3\n速度环 Kp：%4\n速度环 Ki：%5\n写入后保存：%6\n\n错误增益可能导致后续使能时振荡、过流或机构突变。是否继续？")
                               .arg(ids, normalizedCur, normalizedLoc, normalizedSpd, normalizedSpdKi,
                                    saveCheckBox_->isChecked() ? QStringLiteral("是") : QStringLiteral("否"));
    if (QMessageBox::warning(this, QStringLiteral("确认批量写入环路增益"), prompt,
                             QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
    {
        return;
    }

    for (int row = 0; row < table_->rowCount(); ++row)
    {
        if (table_->item(row, ColumnSelect)->checkState() == Qt::Checked)
        {
            table_->item(row, ColumnResult)->setText(QStringLiteral("等待执行"));
        }
    }
    failedMotorIds_.clear();
    sessionBusy_ = true;
    statusLabel_->setText(QStringLiteral("批量事务执行中……"));
    updateControls();
    emit batchRequested(ids, normalizedCur, normalizedLoc, normalizedSpd, normalizedSpdKi, saveCheckBox_->isChecked());
}

void BatchGainWindow::retryFailed()
{
    setSelectedMotorIds(failedMotorIds_);
    startBatch();
}

void BatchGainWindow::selectAllChanged(const bool checked)
{
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        table_->item(row, ColumnSelect)->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    }
}

void BatchGainWindow::setSelectedMotorIds(const QString& commaSeparatedMotorIds)
{
    const QStringList idList = commaSeparatedMotorIds.split(QLatin1Char(','), Qt::SkipEmptyParts);
    const QSet<QString> ids(idList.cbegin(), idList.cend());
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        table_->item(row, ColumnSelect)->setCheckState(
            ids.contains(table_->item(row, ColumnId)->text()) ? Qt::Checked : Qt::Unchecked);
    }
}

void BatchGainWindow::onMotorResult(const int motorId, const bool ok, const QString& message)
{
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        if (table_->item(row, ColumnId)->text().toInt() == motorId)
        {
            table_->item(row, ColumnResult)->setText((ok ? QStringLiteral("成功：") : QStringLiteral("失败：")) + message);
            break;
        }
    }
}

void BatchGainWindow::onBatchFinished(const QString& summary, const QString& failedMotorIds)
{
    sessionBusy_ = false;
    failedMotorIds_ = failedMotorIds;
    statusLabel_->setText(summary);
    updateControls();
}

void BatchGainWindow::updateControls()
{
    const bool enabled = !externalBusy_ && !sessionBusy_;
    startButton_->setEnabled(enabled && table_->rowCount() > 0);
    retryButton_->setEnabled(enabled && !failedMotorIds_.isEmpty());
    table_->setEnabled(enabled);
    currentKpEdit_->setEnabled(enabled);
    locationKpEdit_->setEnabled(enabled);
    speedKpEdit_->setEnabled(enabled);
    speedKiEdit_->setEnabled(enabled);
    selectAllCheckBox_->setEnabled(enabled);
    saveCheckBox_->setEnabled(enabled);
    authorizationCheckBox_->setEnabled(enabled);
}
