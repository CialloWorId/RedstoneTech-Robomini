#include "mainWidget.h"
#include "logWidget.h"
#include "ui_mainWidget.h"

mainWidget::mainWidget(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::mainWidget)
{
    ui->setupUi(this);
    subWidgetConnect = new connectWidget(this);

    ui->slider_SpeedGear->setText("速度挡位: 停");
    ui->slider_AngleBase->setText("底座目标角: 0°");
    ui->slider_AngleJoint1->setText("关节1目标角: 0°");
    ui->slider_AngleJoint2->setText("关节2目标角: 0°");
    ui->slider_AngleJoint3->setText("关节3目标角: 0°");
}

mainWidget::~mainWidget()
{
    delete ui;
}

void mainWidget::on_btn_Connect_clicked()
{
    subWidgetConnect->open();
}

void mainWidget::on_btn_Log_clicked()
{
    if (logWidget::getInstance()->isVisible())
    {
        logWidget::getInstance()->close();
    }
    else
    {
        logWidget::getInstance()->show();
    }
}
