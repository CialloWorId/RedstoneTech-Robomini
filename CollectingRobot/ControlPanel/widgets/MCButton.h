#ifndef MCBUTTON_H
#define MCBUTTON_H

#include <QPushButton>
#include <QPainter>
#include <QStyleOption>

class MCButton: public QPushButton
{
    Q_OBJECT
public:
    explicit MCButton(QWidget *parent = nullptr);

protected:
    void paintEvent(QPaintEvent *event) override;
};

#endif // MCBUTTON_H
