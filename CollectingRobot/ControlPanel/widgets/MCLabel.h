#ifndef MCLABEL_H
#define MCLABEL_H

#include <QLabel>
#include <QPainter>
#include <QStyleOption>

class MCLabel: public QLabel
{
    Q_OBJECT
public:
    explicit MCLabel(QWidget *parent = nullptr);

protected:
    void paintEvent(QPaintEvent *event) override;
};

#endif // MCLABEL_H
