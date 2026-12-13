#ifndef CONNECTWIDGET_H
#define CONNECTWIDGET_H

#include <QDialog>

QT_BEGIN_NAMESPACE
namespace Ui {
class connectWidget;
}
QT_END_NAMESPACE

class connectWidget : public QDialog
{
    Q_OBJECT
public:
    explicit connectWidget(QWidget *parent = nullptr);
    ~connectWidget() override;

private:
    Ui::connectWidget *ui;

signals:

};

#endif // CONNECTWIDGET_H
