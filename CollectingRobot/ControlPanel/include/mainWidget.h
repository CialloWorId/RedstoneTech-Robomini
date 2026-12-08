#ifndef MAINWIDGET_H
#define MAINWIDGET_H

#include "connectWidget.h"
#include <QWidget>
#include <QGraphicsDropShadowEffect>

QT_BEGIN_NAMESPACE
namespace Ui {
class mainWidget;
}
QT_END_NAMESPACE

class mainWidget : public QWidget
{
    Q_OBJECT

public:
    explicit mainWidget(QWidget *parent = nullptr);
    ~mainWidget() override;

private slots:
    void on_btn_Connect_clicked();
    void on_btn_Log_clicked();

private:
    Ui::mainWidget *ui;
    connectWidget *subWidgetConnect;
};
#endif // MAINWIDGET_H
