#ifndef __LOGGER_H__
#define __LOGGER_H__

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <type_traits>
#include "src/init/config.h"

enum class logLevel
{
    Debug, Info, Warn, Error
};

class Logger
{
public:
    ~Logger();
    static Logger log(const char *source = "ESP32", logLevel level = logLevel::Info);
    static bool Init();

    template <typename T>
    Logger &operator<<(const T &value)
    {
        if (!LOG_ENABLE)
        {
            return *this;
        }

        using DecayT = typename std::decay<T>::type;

        if constexpr (std::is_same<DecayT, const char *>::value ||
                      std::is_same<DecayT, char *>::value)
        {
            if (value != nullptr)
            {
                append(value, strlen(value));
            }
        }
        else if constexpr (std::is_same<DecayT, char>::value)
        {
            char ch = static_cast<char>(value);
            append(&ch, 1);
        }
        else if constexpr (std::is_same<DecayT, bool>::value)
        {
            const char *text = value ? "true" : "false";
            append(text, strlen(text));
        }
        else if constexpr (std::is_integral<DecayT>::value)
        {
            char buf[24];
            int n;
            if constexpr (std::is_signed<DecayT>::value)
            {
                n = snprintf(buf, sizeof(buf), "%lld",
                             static_cast<long long>(value));
            }
            else
            {
                n = snprintf(buf, sizeof(buf), "%llu",
                             static_cast<unsigned long long>(value));
            }
            if (n > 0)
            {
                append(buf, static_cast<size_t>(n));
            }
        }
        else if constexpr (std::is_floating_point<DecayT>::value)
        {
            char buf[24];
            int n = snprintf(buf, sizeof(buf), "%.3f",
                             static_cast<double>(value));
            if (n > 0)
            {
                append(buf, static_cast<size_t>(n));
            }
        }
        else
        {
            static_assert(std::is_same<DecayT, void>::value,
                          "Logger: unsupported type");
        }

        return *this;
    }

private:
    char logstr[LOG_SINGLE_SIZE];

    Logger(const char *source, logLevel level);
    void append(const char *str, size_t n);
};

#endif
