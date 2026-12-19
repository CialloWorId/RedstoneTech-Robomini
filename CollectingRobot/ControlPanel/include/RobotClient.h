#ifndef ROBOTCLIENT_H
#define ROBOTCLIENT_H

#include <QObject>
#include <QTcpSocket>
#include <QTimer>
#include <QQueue>
#include "netStatusIcon.h"

class RobotClient : public QObject
{
    Q_OBJECT
public:
    explicit RobotClient(QObject *parent = nullptr);
    void connectToMainCtrl(const QHostAddress &address, quint16 port);
    void connectToMainCtrl(const QString &hostName, quint16 port);
    void disconnect();

private:
    QTcpSocket *socket;
    QTimer *beatTimer;
    QTimer *timeOutTimer;
    bool isConnecting, manualDisConnect;
    QQueue<QString> txQueue;

signals:
    void mainCtrlStatus(netStatus status);
};

#endif // ROBOTCLIENT_H