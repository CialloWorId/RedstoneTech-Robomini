#ifndef MCRADIOBUTTON_H
#define MCRADIOBUTTON_H

#include <QRadioButton>
#include <QPainter>
#include <QStyleOption>

class MCRadioButton: public QRadioButton
{
    Q_OBJECT
public:
    explicit MCRadioButton(QWidget *parent = nullptr);

protected:
    void paintEvent(QPaintEvent *event) override;
};

#endif // MCRADIOBUTTON_H
