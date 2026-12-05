#include "connectWidget.h"
#include "ui_connectWidget.h"

connectWidget::connectWidget(QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::connectWidget)
{
    ui->setupUi(this);
}

connectWidget::~connectWidget()
{
    delete ui;
}
