#ifndef LOGWIDGET_H
#define LOGWIDGET_H

#include <QWidget>
#include <QPlainTextEdit>
#include <QHBoxLayout>

enum logLevel
{
    DEBUG, INFO, WARN, ERROR
};

class logStream: QObject
{
    Q_OBJECT
public:
    explicit logStream(enum logLevel level);
    ~logStream();
    logStream& operator<<(const QString &str);

private:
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
    void appendLog(const QString &logText);

public slots:
    void refreshLog(const QString &logText);
};

#endif // LOGWIDGET_H
