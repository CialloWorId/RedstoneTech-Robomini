#include "RobotClient.h"
#include <QDebug>

RobotClient::RobotClient(QObject *parent)
    : QObject{parent}
{
    socket = new QTcpSocket(this);
    socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);

    beatTimer = new QTimer(this);
    beatTimer->setTimerType(Qt::PreciseTimer);
    beatTimer->setInterval(50);

    timeOutTimer = new QTimer(this);
    timeOutTimer->setSingleShot(true);

    /* isConnecting记录是否正在连接，manualDisConnect记录是否人为断开 */
    isConnecting = false;
    manualDisConnect = false;

    connect(socket, &QTcpSocket::connected, this,
            [this]()->void {
                isConnecting = false;
                timeOutTimer->stop();
                emit mainCtrlStatus(netStatus::CONNECTED_DELAY_5);
    });
    connect(socket, &QTcpSocket::disconnected, this,
            [this]()->void {
                if (isConnecting)
                {
                    isConnecting = false;
                    return;
                }
                if (manualDisConnect)
                {
                    manualDisConnect = false;
                    emit mainCtrlStatus(netStatus::DISCONNECTED);
                }
                else
                {
                    emit mainCtrlStatus(netStatus::CONNECTLOST);
                }
    });
    connect(socket, &QTcpSocket::errorOccurred, this,
            [this]()->void {
                /* 正在连接时发送错误记为连接失败，否则记为连接丢失 */
                if (isConnecting)
                {
                    timeOutTimer->stop();
                    if (socket->state() != QAbstractSocket::UnconnectedState)
                    {
                        socket->abort();
                    }
                    isConnecting = false;
                    emit mainCtrlStatus(netStatus::CONNECTFAILED);
                }
                else
                {
                    if (socket->state() != QAbstractSocket::UnconnectedState)
                    {
                        manualDisConnect = false;
                        socket->abort();
                    }
                }
    });
    connect(timeOutTimer, &QTimer::timeout, this,
            [this]()->void {
                if (!isConnecting)
                {
                    return;
                }
                if (socket->state() != QAbstractSocket::UnconnectedState)
                {
                    socket->abort();
                }
                isConnecting = false;
                emit mainCtrlStatus(netStatus::CONNECTFAILED);
    });
}

void RobotClient::connectToMainCtrl(const QHostAddress &address, quint16 port)
{
    /* 不是未连接状态时忽略连接指令 */
    if (socket->state() != QAbstractSocket::UnconnectedState)
    {
        return;
    }
    /* 先启动超时定时器再连接，防止立即失败后定时器再启动 */
    timeOutTimer->setInterval(5000);
    timeOutTimer->start();
    isConnecting = true;
    emit mainCtrlStatus(netStatus::CONNECTING);
    socket->connectToHost(address, port);
}

void RobotClient::connectToMainCtrl(const QString &hostName, quint16 port)
{
    /* 不是未连接状态时忽略连接指令 */
    if (socket->state() != QAbstractSocket::UnconnectedState)
    {
        return;
    }
    /* 先启动超时定时器再连接，防止立即失败后定时器再启动 */
    timeOutTimer->setInterval(20000);
    timeOutTimer->start();
    isConnecting = true;
    emit mainCtrlStatus(netStatus::CONNECTING);
    socket->connectToHost(hostName, port);
}

void RobotClient::disconnect()
{
    /* 未连接状态忽略断开指令 */
    if (socket->state() == QAbstractSocket::UnconnectedState)
    {
        return;
    }
    /* 正在连接状态按下断开则停止连接 */
    if (isConnecting)
    {
        timeOutTimer->stop();
        if (socket->state() != QAbstractSocket::UnconnectedState)
        {
            socket->abort();
        }
        isConnecting = false;
        emit mainCtrlStatus(netStatus::UNCONNECTED);
        return;
    }
    /* 已连接状态发送急停指令后用disconnectFromHost等发送完指令再断开连接 */
    // TODO：发送急停指令
    manualDisConnect = true;
    socket->disconnectFromHost();
}
