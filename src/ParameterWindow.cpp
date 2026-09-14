#include "ParameterWindow.h"

#include "RS03Parameter.h"

#include <QCheckBox>
#include <QDateTime>
#include <QFile>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QItemSelectionModel>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSet>
#include <QTableWidget>
#include <QStringList>
#include <QTextStream>
#include <QVBoxLayout>

#include <algorithm>

namespace
{
enum ParameterColumn
{
    ColumnIndex = 0,
    ColumnName,
    ColumnType,
    ColumnAccess,
    ColumnMinimum,
    ColumnMaximum,
    ColumnUnit,
    ColumnCurrentValue,
    ColumnNewValue,
    ColumnStatus,
    ColumnRemark,
    ColumnCount
};

QTableWidgetItem* ReadOnlyItem(const QString& text = QString())
{
    auto* item = new QTableWidgetItem(text);
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    return item;
}

QTableWidgetItem* EditableValueItem(const bool writable)
{
    auto* item = new QTableWidgetItem;
    if (!writable)
    {
        item->setFlags(item->flags() & ~Qt::ItemIsEditable);
        item->setText(QStringLiteral("不可写"));
    }
    return item;
}
}

ParameterWindow::ParameterWindow(const int motorId, const MotorModel motorModel, QWidget* parent)
    : QDialog(parent),
      motorId_(motorId),
      motorModel_(motorModel)
{
    setAttribute(Qt::WA_DeleteOnClose, true);
    buildUi();
    populateTable();
    updateControls();
}

int ParameterWindow::motorId() const
{
    return motorId_;
}

void ParameterWindow::buildUi()
{
    setWindowTitle(QStringLiteral("%1 电机 ID %2 单参数表")
                       .arg(MotorModels::toString(motorModel_))
                       .arg(motorId_));
    resize(1420, 820);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(8);

    auto* summaryLayout = new QHBoxLayout;
    summaryLayout->addWidget(new QLabel(QStringLiteral("目标电机"), this));
    auto* idLabel = new QLabel(QStringLiteral("ID %1").arg(motorId_), this);
    idLabel->setStyleSheet(QStringLiteral("font-weight: 600;"));
    summaryLayout->addWidget(idLabel);
    summaryLayout->addSpacing(16);
    summaryLayout->addWidget(new QLabel(QStringLiteral("型号：%1").arg(MotorModels::toString(motorModel_)), this));
    summaryLayout->addSpacing(16);
    protocolLabel_ = new QLabel(QStringLiteral("当前协议：未知"), this);
    summaryLayout->addWidget(protocolLabel_);
    summaryLayout->addStretch(1);
    filterEdit_ = new QLineEdit(this);
    filterEdit_->setPlaceholderText(QStringLiteral("筛选索引、名称、单位或备注"));
    filterEdit_->setMaximumWidth(320);
    summaryLayout->addWidget(new QLabel(QStringLiteral("筛选"), this));
    summaryLayout->addWidget(filterEdit_);
    root->addLayout(summaryLayout);

    auto* buttonLayout = new QHBoxLayout;
    readAllButton_ = new QPushButton(QStringLiteral("读取全部可读参数"), this);
    readSelectedButton_ = new QPushButton(QStringLiteral("读取选中行"), this);
    writeButton_ = new QPushButton(QStringLiteral("写入当前行"), this);
    saveButton_ = new QPushButton(QStringLiteral("保存可存储参数"), this);
    exportButton_ = new QPushButton(QStringLiteral("导出 CSV"), this);
    auto* closeButton = new QPushButton(QStringLiteral("关闭"), this);
    buttonLayout->addWidget(readAllButton_);
    buttonLayout->addWidget(readSelectedButton_);
    buttonLayout->addWidget(writeButton_);
    buttonLayout->addWidget(saveButton_);
    buttonLayout->addWidget(exportButton_);
    buttonLayout->addStretch(1);
    buttonLayout->addWidget(closeButton);
    root->addLayout(buttonLayout);

    auto* optionLayout = new QHBoxLayout;
    saveAfterWriteCheckBox_ = new QCheckBox(QStringLiteral("写入后立即发送保存命令"), this);
    allowHighRiskCheckBox_ = new QCheckBox(
        QStringLiteral("允许写入运行模式、控制指令、环路增益、限值、零位及保护参数"),
        this);
    optionLayout->addWidget(saveAfterWriteCheckBox_);
    optionLayout->addWidget(allowHighRiskCheckBox_);
    optionLayout->addStretch(1);
    root->addLayout(optionLayout);

    auto* warningLabel = new QLabel(
        QStringLiteral(
            "本窗口根据所选机器人 YAML 中的实际 motor_model 使用 RS03 或 RS04 对应的 0x7005 至 0x702E 单参数表。"
            "程序会自动识别目标电机当前生效的是私有协议还是MIT协议，并先发送对应停止帧。"
            "私有协议使用通信类型17、18和22完成读取、写入和保存。MIT协议使用指令14、15和12。"
            "两套协议访问的是同一组0x70xx参数变量。"),
        this);
    warningLabel->setWordWrap(true);
    root->addWidget(warningLabel);

    table_ = new QTableWidget(this);
    table_->setColumnCount(ColumnCount);
    table_->setHorizontalHeaderLabels({
        QStringLiteral("索引"),
        QStringLiteral("名称"),
        QStringLiteral("类型"),
        QStringLiteral("属性"),
        QStringLiteral("最小值"),
        QStringLiteral("最大值"),
        QStringLiteral("单位"),
        QStringLiteral("当前值"),
        QStringLiteral("待写入值"),
        QStringLiteral("状态/原始字节"),
        QStringLiteral("备注")});
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    table_->setAlternatingRowColors(true);
    table_->setWordWrap(false);
    table_->verticalHeader()->setVisible(false);
    table_->horizontalHeader()->setStretchLastSection(true);
    for (int column = ColumnIndex; column <= ColumnUnit; ++column)
    {
        table_->horizontalHeader()->setSectionResizeMode(column, QHeaderView::ResizeToContents);
    }
    table_->horizontalHeader()->setSectionResizeMode(ColumnCurrentValue, QHeaderView::Interactive);
    table_->horizontalHeader()->setSectionResizeMode(ColumnNewValue, QHeaderView::Interactive);
    table_->horizontalHeader()->setSectionResizeMode(ColumnStatus, QHeaderView::Interactive);
    table_->setColumnWidth(ColumnCurrentValue, 140);
    table_->setColumnWidth(ColumnNewValue, 140);
    table_->setColumnWidth(ColumnStatus, 270);
    root->addWidget(table_, 1);

    auto* progressLayout = new QHBoxLayout;
    statusLabel_ = new QLabel(QStringLiteral("等待操作"), this);
    progressBar_ = new QProgressBar(this);
    progressBar_->setRange(0, 1);
    progressBar_->setValue(0);
    progressLayout->addWidget(statusLabel_, 1);
    progressLayout->addWidget(progressBar_, 2);
    root->addLayout(progressLayout);

    connect(readAllButton_, &QPushButton::clicked, this, &ParameterWindow::readAll);
    connect(readSelectedButton_, &QPushButton::clicked, this, &ParameterWindow::readSelected);
    connect(writeButton_, &QPushButton::clicked, this, &ParameterWindow::writeCurrent);
    connect(saveButton_, &QPushButton::clicked, this, &ParameterWindow::saveParameters);
    connect(exportButton_, &QPushButton::clicked, this, &ParameterWindow::exportCsv);
    connect(closeButton, &QPushButton::clicked, this, &QDialog::close);
    connect(filterEdit_, &QLineEdit::textChanged, this, &ParameterWindow::filterRows);
}

void ParameterWindow::populateTable()
{
    const QVector<RS03ParameterDefinition>& definitions = RS03Parameter::all(motorModel_);
    table_->setRowCount(definitions.size());

    for (int row = 0; row < definitions.size(); ++row)
    {
        const RS03ParameterDefinition& definition = definitions.at(row);
        auto* indexItem = ReadOnlyItem(RS03Parameter::indexText(definition.index));
        indexItem->setData(Qt::UserRole, static_cast<int>(definition.index));
        table_->setItem(row, ColumnIndex, indexItem);
        table_->setItem(row, ColumnName, ReadOnlyItem(definition.name));
        table_->setItem(row, ColumnType, ReadOnlyItem(RS03Parameter::typeName(definition.type)));
        table_->setItem(row, ColumnAccess, ReadOnlyItem(RS03Parameter::accessName(definition.access)));
        table_->setItem(row, ColumnMinimum, ReadOnlyItem(definition.minimum));
        table_->setItem(row, ColumnMaximum, ReadOnlyItem(definition.maximum));
        table_->setItem(row, ColumnUnit, ReadOnlyItem(definition.unit));
        table_->setItem(row, ColumnCurrentValue, ReadOnlyItem());
        table_->setItem(row, ColumnNewValue, EditableValueItem(definition.writable()));
        table_->setItem(row, ColumnStatus, ReadOnlyItem(QStringLiteral("未读取")));
        table_->setItem(row, ColumnRemark, ReadOnlyItem(definition.remark));

        if (!definition.readable())
        {
            table_->item(row, ColumnStatus)->setText(QStringLiteral("手册标记为仅写，不执行读取"));
        }
        else if (definition.highRisk())
        {
            table_->item(row, ColumnStatus)->setText(QStringLiteral("高风险参数，写入需单独授权"));
        }
    }
}

void ParameterWindow::setCanAvailable(const bool available)
{
    canAvailable_ = available;
    updateControls();
}

void ParameterWindow::setExternalBusy(const bool busy)
{
    externalBusy_ = busy;
    updateControls();
}

void ParameterWindow::setInitialProtocolText(const QString& protocolText)
{
    protocolLabel_->setText(
        QStringLiteral("当前协议：%1")
            .arg(protocolText.isEmpty() ? QStringLiteral("未知") : protocolText));
}

void ParameterWindow::updateControls()
{
    const bool enabled = canAvailable_ && !externalBusy_ && !sessionBusy_;
    readAllButton_->setEnabled(enabled);
    readSelectedButton_->setEnabled(enabled);
    writeButton_->setEnabled(enabled);
    saveButton_->setEnabled(enabled);
    exportButton_->setEnabled(!sessionBusy_);
    table_->setEnabled(!sessionBusy_ && !externalBusy_);
}

QList<int> ParameterWindow::selectedRows() const
{
    QSet<int> unique;
    const QModelIndexList selected = table_->selectionModel()->selectedRows();
    for (const QModelIndex& index : selected)
    {
        if (!table_->isRowHidden(index.row()))
        {
            unique.insert(index.row());
        }
    }

    if (unique.isEmpty() && table_->currentRow() >= 0 && !table_->isRowHidden(table_->currentRow()))
    {
        unique.insert(table_->currentRow());
    }

    QList<int> rows = unique.values();
    std::sort(rows.begin(), rows.end());
    return rows;
}

QList<int> ParameterWindow::readableRows(const QList<int>& rows) const
{
    QList<int> result;
    for (const int row : rows)
    {
        const QTableWidgetItem* item = table_->item(row, ColumnIndex);
        if (item == nullptr)
        {
            continue;
        }
        const RS03ParameterDefinition* definition =
            RS03Parameter::find(motorModel_, static_cast<uint16_t>(item->data(Qt::UserRole).toInt()));
        if (definition != nullptr && definition->readable())
        {
            result.push_back(row);
        }
    }
    return result;
}

QString ParameterWindow::indexesForRows(const QList<int>& rows) const
{
    QStringList indexes;
    for (const int row : rows)
    {
        const QTableWidgetItem* item = table_->item(row, ColumnIndex);
        if (item != nullptr)
        {
            indexes.push_back(QStringLiteral("0x%1")
                                  .arg(item->data(Qt::UserRole).toInt(), 4, 16, QLatin1Char('0')));
        }
    }
    return indexes.join(QLatin1Char(','));
}

void ParameterWindow::readAll()
{
    QList<int> rows;
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        if (!table_->isRowHidden(row))
        {
            rows.push_back(row);
        }
    }
    rows = readableRows(rows);
    if (!rows.isEmpty())
    {
        emit readRequested(motorId_, indexesForRows(rows));
    }
}

void ParameterWindow::readSelected()
{
    const QList<int> selected = selectedRows();
    if (selected.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("未选择参数"), QStringLiteral("请先选中一行或多行参数。"));
        return;
    }

    const QList<int> rows = readableRows(selected);
    if (rows.isEmpty())
    {
        QMessageBox::information(
            this,
            QStringLiteral("没有可读参数"),
            QStringLiteral("选中的参数均在手册中标记为仅写，程序不会发送读取指令。"));
        return;
    }
    emit readRequested(motorId_, indexesForRows(rows));
}

void ParameterWindow::writeCurrent()
{
    const int row = table_->currentRow();
    if (row < 0)
    {
        QMessageBox::information(this, QStringLiteral("未选择参数"), QStringLiteral("请选择需要写入的参数行。"));
        return;
    }

    const int parameterIndex = table_->item(row, ColumnIndex)->data(Qt::UserRole).toInt();
    const RS03ParameterDefinition* definition =
        RS03Parameter::find(motorModel_, static_cast<uint16_t>(parameterIndex));
    if (definition == nullptr)
    {
        return;
    }

    if (!definition->writable())
    {
        QMessageBox::warning(this, QStringLiteral("参数不可写"), QStringLiteral("该参数在手册中标记为只读。"));
        return;
    }

    if (definition->highRisk() && !allowHighRiskCheckBox_->isChecked())
    {
        QMessageBox::warning(
            this,
            QStringLiteral("高风险参数保护"),
            QStringLiteral("该参数会影响运行模式、控制输出、增益、限值、零位或保护行为。请先勾选高风险参数写入授权。"));
        return;
    }

    const QString value = table_->item(row, ColumnNewValue)->text().trimmed();
    if (value.isEmpty() || value == QStringLiteral("不可写"))
    {
        QMessageBox::warning(this, QStringLiteral("输入为空"), QStringLiteral("请在待写入值列输入目标值。"));
        return;
    }

    QString warning = QStringLiteral(
        "将停止电机 ID %1，并写入参数 %2 %3。\n\n"
        "当前值：%4\n"
        "目标值：%5\n"
        "写入后保存：%6\n\n"
        "%7\n\n是否继续？")
        .arg(motorId_)
        .arg(RS03Parameter::indexText(definition->index))
        .arg(definition->name)
        .arg(table_->item(row, ColumnCurrentValue)->text().isEmpty()
                 ? QStringLiteral("尚未读取或参数仅写")
                 : table_->item(row, ColumnCurrentValue)->text())
        .arg(value)
        .arg(saveAfterWriteCheckBox_->isChecked() ? QStringLiteral("是") : QStringLiteral("否"))
        .arg(definition->remark.isEmpty() ? QStringLiteral("请确认参数含义和范围。") : definition->remark);

    if (definition->highRisk())
    {
        warning += QStringLiteral("\n\n这是高风险参数。错误值可能导致电机在后续使能时突变、振荡、过流或超速。");
    }
    if (!definition->readable())
    {
        warning += QStringLiteral("\n\n该参数在手册中标记为仅写，写入后无法通过MIT指令14或私有协议通信类型17回读验证。");
    }

    const QMessageBox::StandardButton answer = QMessageBox::warning(
        this,
        QStringLiteral("确认写入电机参数"),
        warning,
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);
    if (answer != QMessageBox::Yes)
    {
        return;
    }

    emit writeRequested(
        motorId_,
        parameterIndex,
        value,
        saveAfterWriteCheckBox_->isChecked());
}

void ParameterWindow::saveParameters()
{
    const QMessageBox::StandardButton answer = QMessageBox::warning(
        this,
        QStringLiteral("确认保存参数"),
        QStringLiteral(
            "将停止电机 ID %1，并发送保存当前可存储参数的命令。\n\n"
            "程序会自动识别当前协议。私有协议使用通信类型22保存，MIT协议使用指令12保存。\n"
            "保存后仍应重新上电并回读可读参数验证。是否继续？")
            .arg(motorId_),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);
    if (answer == QMessageBox::Yes)
    {
        emit saveRequested(motorId_);
    }
}

int ParameterWindow::rowForIndex(const int parameterIndex) const
{
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        const QTableWidgetItem* item = table_->item(row, ColumnIndex);
        if (item != nullptr && item->data(Qt::UserRole).toInt() == parameterIndex)
        {
            return row;
        }
    }
    return -1;
}

void ParameterWindow::onParameterSessionStarted(
    const int motorId,
    const QString& protocolName,
    const int total,
    const QString& message)
{
    if (motorId != motorId_)
    {
        return;
    }
    sessionBusy_ = true;
    protocolLabel_->setText(QStringLiteral("当前协议：%1").arg(protocolName));
    statusLabel_->setText(message);
    progressBar_->setRange(0, std::max(1, total));
    progressBar_->setValue(0);
    updateControls();
}

void ParameterWindow::onParameterReadResult(
    const int motorId,
    const int parameterIndex,
    const bool ok,
    const QString& value,
    const QString& rawHex,
    const QString& message)
{
    if (motorId != motorId_)
    {
        return;
    }

    const int row = rowForIndex(parameterIndex);
    if (row < 0)
    {
        return;
    }

    if (ok)
    {
        table_->item(row, ColumnCurrentValue)->setText(value);
        const RS03ParameterDefinition* definition =
            RS03Parameter::find(motorModel_, static_cast<uint16_t>(parameterIndex));
        if (definition != nullptr && definition->writable())
        {
            QTableWidgetItem* newValue = table_->item(row, ColumnNewValue);
            if (newValue != nullptr && newValue->text().trimmed().isEmpty())
            {
                newValue->setText(value);
            }
        }
        table_->item(row, ColumnStatus)->setText(
            rawHex.isEmpty() ? message : QStringLiteral("%1；RAW %2").arg(message, rawHex));
    }
    else
    {
        table_->item(row, ColumnStatus)->setText(message);
    }

    progressBar_->setValue(std::min(progressBar_->maximum(), progressBar_->value() + 1));
}

void ParameterWindow::onParameterWriteResult(
    const int motorId,
    const int parameterIndex,
    const bool ok,
    const QString& value,
    const QString& message)
{
    if (motorId != motorId_)
    {
        return;
    }

    const int row = rowForIndex(parameterIndex);
    if (row >= 0)
    {
        table_->item(row, ColumnStatus)->setText(message);
        if (ok && !value.isEmpty())
        {
            const RS03ParameterDefinition* definition =
                RS03Parameter::find(motorModel_, static_cast<uint16_t>(parameterIndex));
            if (definition != nullptr && definition->readable())
            {
                table_->item(row, ColumnCurrentValue)->setText(value);
            }
            table_->item(row, ColumnNewValue)->setText(value);
        }
    }

    if (!ok)
    {
        QMessageBox::warning(this, QStringLiteral("参数写入未完成"), message);
    }
    else
    {
        QMessageBox::information(this, QStringLiteral("参数写入完成"), message);
    }
}

void ParameterWindow::onParameterSessionFinished(const int motorId, const QString& message)
{
    if (motorId != motorId_)
    {
        return;
    }
    sessionBusy_ = false;
    statusLabel_->setText(message);
    if (progressBar_->maximum() > 0)
    {
        progressBar_->setValue(progressBar_->maximum());
    }
    updateControls();
}

void ParameterWindow::filterRows(const QString& text)
{
    const QString key = text.trimmed();
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        QString combined;
        for (const int column : {
                 ColumnIndex,
                 ColumnName,
                 ColumnType,
                 ColumnAccess,
                 ColumnUnit,
                 ColumnRemark})
        {
            const QTableWidgetItem* item = table_->item(row, column);
            if (item != nullptr)
            {
                combined += item->text();
                combined += QLatin1Char(' ');
            }
        }
        table_->setRowHidden(row, !key.isEmpty() && !combined.contains(key, Qt::CaseInsensitive));
    }
}

QString ParameterWindow::csvEscape(const QString& text)
{
    QString escaped = text;
    escaped.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return QStringLiteral("\"%1\"").arg(escaped);
}

void ParameterWindow::exportCsv()
{
    const QString defaultName = QStringLiteral("%1_motor_%2_parameters_%3.csv")
                                    .arg(MotorModels::toString(motorModel_).toLower())
                                    .arg(motorId_)
                                    .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("导出电机参数表"),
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
    stream << "motor_id,index,name,type,access,minimum,maximum,unit,current_value,new_value,status,remark\n";
    for (int row = 0; row < table_->rowCount(); ++row)
    {
        QStringList fields;
        fields.push_back(csvEscape(QString::number(motorId_)));
        for (int column = 0; column < ColumnCount; ++column)
        {
            const QTableWidgetItem* item = table_->item(row, column);
            fields.push_back(csvEscape(item == nullptr ? QString() : item->text()));
        }
        stream << fields.join(QLatin1Char(',')) << '\n';
    }

    statusLabel_->setText(QStringLiteral("已导出：%1").arg(path));
}
