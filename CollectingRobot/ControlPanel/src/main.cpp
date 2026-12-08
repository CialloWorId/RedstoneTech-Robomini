#include "mainWidget.h"
#include "logWidget.h"
#include "clickSoundFilter.h"
#include <QApplication>
#include <QFontDatabase>

void loadFont(enum logLevel &resultLevel, QString &resultMessage)
{
    int fontID = QFontDatabase::addApplicationFont(":/folder/res/font/unifont-16.0.04.ttf");
    if (fontID == -1)
    {
        resultLevel = WARN;
        resultMessage = "字体加载失败，继续以默认字体运行";
        return;
    }
    QStringList families = QFontDatabase::applicationFontFamilies(fontID);
    if (families.isEmpty())
    {
        resultLevel = WARN;
        resultMessage = "未能获取字体族名，继续以默认字体运行";
        return;
    }
    QString family = families.first();
    resultLevel = INFO;
    resultMessage = "已加载字体族: " + family;
    QFont myFont;
    myFont.setFamily(family);
    QApplication::setFont(myFont);
}

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);

    enum logLevel resultLevel;
    QString resultMessage;
    loadFont(resultLevel, resultMessage);
    logWidget::getInstance();
    logWidget::log(resultMessage, resultLevel);

    clickSoundFilter *filter = new clickSoundFilter(&a);
    a.installEventFilter(filter);

    mainWidget w;
    w.show();
    return QApplication::exec();
}
