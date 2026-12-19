#include "MCTabWidget.h"
#include <qtabbar.h>

MCTabWidget::MCTabWidget(QWidget *parent): QTabWidget(parent)
{
    connect(this, &MCTabWidget::currentChanged, this, &MCTabWidget::changeTabBar);
}

void MCTabWidget::changeTabBar(int index)
{
    if (index == 0)
    {
        tabBar()->setStyleSheet(R"(
            QTabBar::tab:selected {
                border-image: url(:/folder/res/background/button/tabBar_selected_left.png) 12 12 12 12 stretch stretch;
                padding-bottom: 16px;
                margin-bottom: 0px;
            }
        )");
    }
    else
    {
        tabBar()->setStyleSheet(R"(
            QTabBar::tab:selected {
                border-image: url(:/folder/res/background/button/tabBar_selected_right.png) 12 12 12 12 stretch stretch;
                padding-bottom: 16px;
                margin-bottom: 0px;
            }
        )");
    }
}
