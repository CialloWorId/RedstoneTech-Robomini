#ifndef LOGWIDGET_H
#define LOGWIDGET_H

#include <QWidget>
#include <QPlainTextEdit>
#include <QHBoxLayout>
#include <QDateTime>

enum logLevel
{
    DEBUG, INFO, WARN, ERROR
};

class logWidget;

class logStream
{
    friend class logWidget;

public:
    ~logStream();
    logStream& operator<<(const QString &str);
    logStream& operator<<(const QChar ch);
    logStream& operator<<(const int number);
    logStream& operator<<(const double number);

private:
    explicit logStream(enum logLevel level);
    enum logLevel level;
    QString message;
};

class logWidget: public QWidget
{
    Q_OBJECT
private:
    static logWidget* widgetInstance;
    QPlainTextEdit *plainTextEdit;
    QHBoxLayout *totalLayout;

public:
    explicit logWidget(QWidget *parent = nullptr);
    static logWidget* getInstance();
    static void log(QString message, enum logLevel level = INFO);
    static logStream log(enum logLevel level = INFO);

signals:
    void appendLog(const QString &logText, const QTextCharFormat &logFormat);

public slots:
    void refreshLog(const QString &logText, const QTextCharFormat &logFormat);
};

#endif // LOGWIDGET_H
