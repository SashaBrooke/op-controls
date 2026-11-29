#ifndef TIME_UTILS_H
#define TIME_UTILS_H

#define FREQ2PERIOD(freq) ((freq) != 0 ? (1.0f / (freq)) : 0.0f) // Converts a frequency in Hz to a period in seconds
#define SECS2MSECS(secs)  ((secs) * 1000.0f)                      // Converts a time from seconds to milliseconds
#define SECS2USECS(secs)  ((secs) * 1000000.0f)                   // Converts a time from seconds to micro-seconds
#define MSECS2SECS(msecs)  ((msecs) / 1000.0f)                    // Converts a time from milliseconds to seconds
#define USECS2SECS(usecs)  ((usecs) / 1000000.0f)                 // Converts a time from micro-seconds to seconds

#endif // TIME_UTILS_H
