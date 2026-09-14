#include "MainWindow.h"

#include <QApplication>
#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>

namespace
{
QString ResolveDefaultConfigPath(const QStringList& arguments)
{
    if (arguments.size() >= 2)
    {
        return QFileInfo(arguments.at(1)).absoluteFilePath();
    }

    const QString appDir = QCoreApplication::applicationDirPath();
    const QString besideExecutable = QDir(appDir).filePath(QStringLiteral("config/can_config.json"));
    if (QFileInfo::exists(besideExecutable))
    {
        return besideExecutable;
    }

    const QString sourceStyle = QDir(appDir).filePath(QStringLiteral("../config/can_config.json"));
    return QFileInfo(sourceStyle).absoluteFilePath();
}

QString ResolveDefaultRobotConfigPath(const QStringList& arguments)
{
    if (arguments.size() >= 3)
    {
        return QFileInfo(arguments.at(2)).absoluteFilePath();
    }

    const QString appDir = QCoreApplication::applicationDirPath();
    const QString besideExecutable = QDir(appDir).filePath(
        QStringLiteral("config/robots/SJ_H_J_020_S.yaml"));
    if (QFileInfo::exists(besideExecutable))
    {
        return besideExecutable;
    }

    const QString sourceStyle = QDir(appDir).filePath(
        QStringLiteral("../config/robots/SJ_H_J_020_S.yaml"));
    return QFileInfo(sourceStyle).absoluteFilePath();
}
}

int main(int argc, char* argv[])
{
    QApplication application(argc, argv);
    QCoreApplication::setApplicationName(QStringLiteral("RobStrideProtocolTool"));
    QCoreApplication::setOrganizationName(QStringLiteral("HexRobot"));

    MainWindow window(
        ResolveDefaultConfigPath(application.arguments()),
        ResolveDefaultRobotConfigPath(application.arguments()));
    window.show();
    return application.exec();
}
