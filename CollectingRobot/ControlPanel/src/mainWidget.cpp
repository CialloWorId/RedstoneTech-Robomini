#include "mainWidget.h"
#include "ui_mainWidget.h"
#include "netStatusIcon.h"
#include "MCLabel.h"
#include <QButtonGroup>
#include <QHostAddress>

mainWidget::mainWidget(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::mainWidget)
{
    ui->setupUi(this);

    robotClient = new RobotClient(this);

    ui->stackedWidget->setCurrentWidget(ui->page_Main);

    ui->slider_SpeedGear->setText("速度挡位: 停");
    ui->slider_AngleBase->setText("底座目标角: 0°");
    ui->slider_AngleJoint1->setText("关节1目标角: 0°");
    ui->slider_AngleJoint2->setText("关节2目标角: 0°");
    ui->slider_AngleJoint3->setText("关节3目标角: 0°");

    /* 给ButtonGroup里的按钮设置id */
    ui->btnGroup_MainCtrl->setId(ui->rbtn_MainCtrl_IP, 0);
    ui->btnGroup_MainCtrl->setId(ui->rbtn_MainCtrl_mDNS, 1);
    ui->btnGroup_EndCAM->setId(ui->rbtn_EndCAM_IP, 0);
    ui->btnGroup_EndCAM->setId(ui->rbtn_EndCAM_mDNS, 1);
    ui->btnGroup_FrontCAM->setId(ui->rbtn_FrontCAM_MJPEG, 0);
    ui->btnGroup_FrontCAM->setId(ui->rbtn_FrontCAM_RTSP, 1);

    /* 设备连接界面输入框切换，未选择的设置readOnly */
    connect(ui->btnGroup_MainCtrl, &QButtonGroup::idClicked, this,
            [this](int id) {
                ui->lineEdit_MainCtrl_IP->setReadOnly(id != 0);
                ui->lineEdit_MainCtrl_mDNS->setReadOnly(id != 1);
            });
    connect(ui->btnGroup_EndCAM, &QButtonGroup::idClicked, this,
            [this](int id) {
                ui->lineEdit_EndCAM_IP->setReadOnly(id != 0);
                ui->lineEdit_EndCAM_mDNS->setReadOnly(id != 1);
            });
    connect(ui->btnGroup_FrontCAM, &QButtonGroup::idClicked, this,
            [this](int id) {
                ui->lineEdit_FrontCAM_MJPEG->setReadOnly(id != 0);
                ui->lineEdit_FrontCAM_RTSP->setReadOnly(id != 1);
            });

    /* 将各个client内更新socket状态的信号连接到接口函数 */
    connect(robotClient, &RobotClient::mainCtrlStatus,
            [this](netStatus status)->void {
                socketInterface(DeviceId::MainCtrl, status);
    });
}

mainWidget::~mainWidget()
{
    delete ui;
}

/* 标签页跳转 */
void mainWidget::on_btn_Device_clicked()
{ ui->stackedWidget->setCurrentWidget(ui->page_Device); }
void mainWidget::on_btn_Setup_clicked()
{ ui->stackedWidget->setCurrentWidget(ui->page_Setup); }
void mainWidget::on_btn_Log_clicked()
{ ui->stackedWidget->setCurrentWidget(ui->page_Log); }
void mainWidget::on_btn_DeviveComplete_clicked()
{ ui->stackedWidget->setCurrentWidget(ui->page_Main); }
void mainWidget::on_btn_SetupComplete_clicked()
{ ui->stackedWidget->setCurrentWidget(ui->page_Main); }
void mainWidget::on_btn_LogComplete_clicked()
{ ui->stackedWidget->setCurrentWidget(ui->page_Main); }

/* 清空输入框 */
void mainWidget::on_btn_ConnectClean_clicked()
{
    ui->lineEdit_MainCtrl_IP->clear();
    ui->lineEdit_MainCtrl_mDNS->clear();
    ui->lineEdit_MainCtrl_Port->clear();
    ui->lineEdit_EndCAM_IP->clear();
    ui->lineEdit_EndCAM_mDNS->clear();
    ui->lineEdit_EndCAM_Port->clear();
    ui->lineEdit_FrontCAM_MJPEG->clear();
    ui->lineEdit_FrontCAM_RTSP->clear();
    ui->lineEdit_FrontCAM_Port->clear();
}

/* 连接与断开设备 */
void mainWidget::on_btn_DeviceConnect_clicked()
{
    if (ui->btnGroup_MainCtrl->checkedId())
    {
        QString hostName = ui->lineEdit_MainCtrl_mDNS->text();
        qint16 port = ui->lineEdit_MainCtrl_Port->text().toUShort();
        robotClient->connectToMainCtrl(hostName, port);
    }
    else
    {
        QHostAddress address = QHostAddress(ui->lineEdit_MainCtrl_IP->text());
        qint16 port = ui->lineEdit_MainCtrl_Port->text().toUShort();
        robotClient->connectToMainCtrl(address, port);
    }
}
void mainWidget::on_btn_DeviceDisconnect_clicked()
{
    robotClient->disconnect();
}

/* 各个client类内的socket的状态与界面的接口 */
void mainWidget::socketInterface(DeviceId id, netStatus status)
{
    /* 界面上显示连接状态的控件的句柄，依照id赋值 */
    netStatusIcon *statusHandle_1 = nullptr;
    netStatusIcon *statusHandle_2 = nullptr;
    MCLabel *labelHandle_1 = nullptr;
    MCLabel *labelHandle_2 = nullptr;

    switch(id)
    {
    case DeviceId::MainCtrl:
        statusHandle_1 = ui->netStatus_MainCtrl;
        statusHandle_2 = ui->netStatus_MainCtrl_2;
        labelHandle_1 = ui->label_MainCtrlStatus;
        labelHandle_2 = ui->label_MainCtrlStatus_2;
        break;
    case DeviceId::EndCAM:
        statusHandle_1 = ui->netStatus_EndCAM;
        statusHandle_2 = ui->netStatus_EndCAM_2;
        labelHandle_1 = ui->label_EndCAMStatus;
        labelHandle_2 = ui->label_EndCAMStatus_2;
        break;
    case DeviceId::FrontCAM:
        statusHandle_1 = ui->netStatus_FrontCAM;
        statusHandle_2 = ui->netStatus_FrontCAM_2;
        labelHandle_1 = ui->label_FrontCAMStatus;
        labelHandle_2 = ui->label_FrontCAMStatus_2;
        break;
    }

    statusHandle_1->setStatus(status);
    statusHandle_2->setStatus(status);

    switch(status)
    {
    case netStatus::CONNECTING:
        labelHandle_1->setText("正在连接");
        labelHandle_2->setText("正在连接");
        break;
    case netStatus::UNCONNECTED:
        labelHandle_1->setText("未连接");
        labelHandle_2->setText("未连接");
        break;
    case netStatus::CONNECTFAILED:
        labelHandle_1->setText("连接失败");
        labelHandle_2->setText("连接失败");
        break;
    case netStatus::CONNECTLOST:
        labelHandle_1->setText("连接丢失");
        labelHandle_2->setText("连接丢失");
        break;
    case netStatus::DISCONNECTED:
        labelHandle_1->setText("已断开");
        labelHandle_2->setText("已断开");
        break;
    default:
        labelHandle_1->setText("已连接");
        labelHandle_2->setText("已连接");
    }
}
