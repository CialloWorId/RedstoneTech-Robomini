#ifndef __LOGGER_H__
#define __LOGGER_H__

#include <string>

enum logLevel
{
    DEBUG, INFO, WARN, ERROR
};

class Logger
{
public:
    Logger();
    Logger &log(const std::string &source, enum logLevel = INFO);
    Logger &operator<<(const std::string &str);
    Logger &operator<<(const uint8_t ch);
    Logger &operator<<(const uint16_t number);
    Logger &operator<<(const float number);

private:
    std::string LogBuf;
};

#endif