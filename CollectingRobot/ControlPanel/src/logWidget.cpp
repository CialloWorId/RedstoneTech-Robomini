#include "logWidget.h"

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

logStream& logStream::operator<<(const QChar ch)
{
    this->message += ch;
    return *this;
}

logStream& logStream::operator<<(const int number)
{
    this->message += QString::number(number);
    return *this;
}

logStream& logStream::operator<<(const double number)
{
    this->message += QString::number(number, 'f', 3);
    return *this;
}

logWidget::logWidget(QWidget *parent): QWidget(parent)
{
    plainTextEdit = new QPlainTextEdit(this);
    plainTextEdit->setReadOnly(true);
    plainTextEdit->setMaximumBlockCount(5000);
    plainTextEdit->setStyleSheet("QPlainTextEdit { font-size: 12pt; }");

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
    QTextCharFormat logFormat;

    QString timeStamp = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
    logText += '[' + timeStamp + ']' + ' ';

    switch (level)
    {
    case DEBUG:
        logText += "[Debug] >> ";
        logFormat.setForeground(Qt::blue);
        break;
    case INFO:
        logText += "[Info] >> ";
        logFormat.setForeground(Qt::black);
        break;
    case WARN:
        logText += "[Warn] >> ";
        logFormat.setForeground(Qt::darkYellow);
        break;
    case ERROR:
        logText += "[Error] >> ";
        logFormat.setForeground(Qt::red);
        break;
    }

    logText += message;

    emit widgetInstance->appendLog(logText, logFormat);
}

logStream logWidget::log(enum logLevel level)
{
    return logStream(level);
}

void logWidget::refreshLog(const QString &logText, const QTextCharFormat &logFormat)
{
    QTextCursor cursor = plainTextEdit->textCursor();
    if (!plainTextEdit->document()->isEmpty())
    {
        cursor.insertBlock();
    }
    cursor.setCharFormat(logFormat);
    cursor.insertText(logText);
    plainTextEdit->setTextCursor(cursor);
}
