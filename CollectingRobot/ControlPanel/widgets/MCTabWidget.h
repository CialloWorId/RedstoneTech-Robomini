#ifndef MCTABWIDGET_H
#define MCTABWIDGET_H

#include <QTabWidget>

class MCTabWidget: public QTabWidget
{
    Q_OBJECT
public:
    explicit MCTabWidget(QWidget *parent = nullptr);

public slots:
    void changeTabBar(int index);
};

#endif // MCTABWIDGET_H
