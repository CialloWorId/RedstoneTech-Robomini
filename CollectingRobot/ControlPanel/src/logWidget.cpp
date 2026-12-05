#include "logWidget.h"
#include <QDateTime>

logWidget* logWidget::widgetInstance = nullptr;

logStream::logStream(enum logLevel level)
{
    this->level = level;
}

logStream::~logStream()
{
    logWidget::log(this->message, this->level);
}

logStream& logStream::operator<<(const QString &str)
{
    this->message += str;
    return *this;
}

logWidget::logWidget(QWidget *parent): QWidget(parent)
{
    plainTextEdit = new QPlainTextEdit(this);
    plainTextEdit->setReadOnly(true);
    plainTextEdit->setMaximumBlockCount(5000);

    totalLayout = new QHBoxLayout(this);
    totalLayout->addWidget(plainTextEdit);

    this->setWindowTitle("日志窗口");
    this->setMinimumSize(300, 400);
    this->resize(600, 800);
    this->setWindowFlag(Qt::Window);

    connect(this, &logWidget::appendLog, this, &logWidget::refreshLog);
}

logWidget* logWidget::getInstance()
{
    if (widgetInstance == nullptr)
    {
        widgetInstance = new logWidget();
        connect(qApp, &QCoreApplication::aboutToQuit,
                []()->void {
                    if (widgetInstance)
                    {
                        delete widgetInstance;
                        widgetInstance = nullptr;
                    }
        });
    }
    return widgetInstance;
}

void logWidget::log(QString message, logLevel level)
{
    QString logText;

    QString timeStamp = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
    logText += '[' + timeStamp + ']';

    switch (level)
    {
    case DEBUG:
        logText += "[Debug] >> ";
        break;
    case INFO:
        logText += "[Info] >> ";
        break;
    case WARN:
        logText += "[Warn] >> ";
        break;
    case ERROR:
        logText += "[Error] >> ";
        break;
    }

    logText += message;

    emit widgetInstance->appendLog(logText);
}

logStream logWidget::log(enum logLevel level)
{
    return logStream(level);
}

void logWidget::refreshLog(const QString &logText)
{
    plainTextEdit->appendPlainText(logText);
    plainTextEdit->textCursor().movePosition(QTextCursor::End);
}
