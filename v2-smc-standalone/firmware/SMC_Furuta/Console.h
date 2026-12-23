/*
 * Console.h - text in/out over USB serial AND the WiFi console (TCP port 23).
 * Everything printed goes to both; commands are accepted from both.
 */
#ifndef FURUTA_CONSOLE_H
#define FURUTA_CONSOLE_H

#include <Arduino.h>

namespace Console {
    void begin();
    void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
    void print(const char *s);
    // A complete line from USB or WiFi (without CR/LF), or false if none yet.
    bool readLine(char *out, size_t n);
    // From the control task (never blocks): queued, printed by the console task.
    void post(const char *s);
    void flushPosts();
    // web page support: lines typed on the page go in like console lines; recent
    // console output is kept for the page to fetch (live status / data lines skipped)
    void inject(const char *line);
    uint32_t logSeq();
    // calls fn(seq, line) for every kept line newer than 'since' (oldest first)
    void logSince(uint32_t since, void (*fn)(uint32_t, const char *, void *), void *ctx);
}

#endif
