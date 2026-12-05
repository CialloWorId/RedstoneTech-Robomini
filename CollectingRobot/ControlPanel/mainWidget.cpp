#include "mainWidget.h"
#include "ui_mainWidget.h"

mainWidget::mainWidget(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::mainWidget)
{
    ui->setupUi(this);
    subWidgetConnect = new connectWidget(this);
}

mainWidget::~mainWidget()
{
    delete ui;
}

void mainWidget::on_btn_Connect_clicked()
{
    subWidgetConnect->open();
}
