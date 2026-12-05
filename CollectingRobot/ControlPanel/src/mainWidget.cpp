#include "mainWidget.h"
#include "logWidget.h"
#include "ui_mainWidget.h"

mainWidget::mainWidget(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::mainWidget)
{
    ui->setupUi(this);
    subWidgetConnect = new connectWidget(this);
    logWidget::getInstance();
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
