#ifndef MAINWIDGET_H
#define MAINWIDGET_H

#include <QWidget>
#include <QGraphicsDropShadowEffect>
#include "netStatusIcon.h"
#include "RobotClient.h"

QT_BEGIN_NAMESPACE
namespace Ui {
class mainWidget;
}
QT_END_NAMESPACE

enum class DeviceId
{
    MainCtrl, EndCAM, FrontCAM
};

class mainWidget : public QWidget
{
    Q_OBJECT

public:
    explicit mainWidget(QWidget *parent = nullptr);
    ~mainWidget() override;

private:
    void socketInterface(DeviceId id, netStatus status);

private slots:
    void on_btn_Log_clicked();
    void on_btn_Device_clicked();
    void on_btn_Setup_clicked();
    void on_btn_DeviveComplete_clicked();
    void on_btn_SetupComplete_clicked();
    void on_btn_LogComplete_clicked();

    void on_btn_ConnectClean_clicked();  
    void on_btn_DeviceConnect_clicked();
    void on_btn_DeviceDisconnect_clicked();

private:
    Ui::mainWidget *ui;
    RobotClient *robotClient;
};
#endif // MAINWIDGET_H
