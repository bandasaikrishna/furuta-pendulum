#include "Console.h"
#include "Net.h"
#include <stdarg.h>

static SemaphoreHandle_t mux;
static char usbLine[160], netLine[160];
static size_t usbLen = 0, netLen = 0;
static bool usbCR = false, netCR = false;

// ---- web: injected lines + kept output ----
static const int IQ = 8;
static char injQ[IQ][160];
static volatile uint8_t injHead = 0, injTail = 0;
static const int LN = 48;
static struct { uint32_t seq; char txt[150]; } logRing[LN];
static uint32_t logCount = 0;
static char logPart[150];
static size_t logPartLen = 0;

static bool keepLine(const char *l) {
    if (!l[0]) return false;
    if ((l[0] >= '0' && l[0] <= '9') || l[0] == '-') return false;        // data / record rows
    const char *t = strstr(l, " t=");                                      // 10 Hz live status lines
    if (t && t - l <= 8 && l[0] >= 'A' && l[0] <= 'Z') return false;
    return true;
}
static void logPush(const char *l) {
    if (!keepLine(l)) return;
    auto &e = logRing[logCount % LN];
    strncpy(e.txt, l, sizeof(e.txt) - 1);
    e.txt[sizeof(e.txt) - 1] = 0;
    e.seq = ++logCount;
}
static void logFeed(const char *s, size_t n) {
    for (size_t i = 0; i < n; i++) {
        char c = s[i];
        if (c == '\r') continue;
        if (c == '\n') { logPart[logPartLen] = 0; logPush(logPart); logPartLen = 0; continue; }
        if (logPartLen < sizeof(logPart) - 1) logPart[logPartLen++] = c;
    }
}

void Console::inject(const char *line) {
    uint8_t nx = (injHead + 1) % IQ;
    if (nx == injTail) return;
    strncpy(injQ[injHead], line, 159);
    injQ[injHead][159] = 0;
    injHead = nx;
}
uint32_t Console::logSeq() { return logCount; }
void Console::logSince(uint32_t since, void (*fn)(uint32_t, const char *, void *), void *ctx) {
    xSemaphoreTake(mux, portMAX_DELAY);
    uint32_t first = logCount > LN ? logCount - LN + 1 : 1;
    if (since + 1 > first) first = since + 1;
    for (uint32_t q = first; q <= logCount; q++) fn(q, logRing[(q - 1) % LN].txt, ctx);
    xSemaphoreGive(mux);
}

static const int QN = 16;
static char msgQ[QN][160];
static volatile uint8_t qHead = 0, qTail = 0;

void Console::begin() {
    mux = xSemaphoreCreateMutex();
}

static void out(const char *s, size_t n) {
    if (Serial) Serial.write((const uint8_t *)s, n);   // USB: dropped when no PC is attached
    Net::write(s, n);
    logFeed(s, n);
}

void Console::print(const char *s) {
    xSemaphoreTake(mux, portMAX_DELAY);
    out(s, strlen(s));
    xSemaphoreGive(mux);
}

void Console::printf(const char *fmt, ...) {
    char buf[320];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = sizeof buf - 1;
    // TCP clients (PuTTY, telnet) want CR LF
    char conv[400];
    size_t m = 0;
    for (int i = 0; i < n && m < sizeof conv - 2; i++) {
        if (buf[i] == '\n' && (i == 0 || buf[i - 1] != '\r')) conv[m++] = '\r';
        conv[m++] = buf[i];
    }
    xSemaphoreTake(mux, portMAX_DELAY);
    out(conv, m);
    xSemaphoreGive(mux);
}

static bool feed(int c, char *line, size_t &len, bool &prevCR, char *outBuf, size_t n) {
    bool cr = prevCR;
    prevCR = (c == '\r');
    if (c == '\n' && cr) return false;       // CR LF counts as one line end
    if (c == '\r' || c == '\n') {
        line[len] = 0;                        // an empty line counts too (wizard: "press Enter")
        strncpy(outBuf, line, n - 1);
        outBuf[n - 1] = 0;
        len = 0;
        return true;
    }
    if (c == 8 || c == 127) { if (len) len--; return false; }
    if (c < 32 || c > 126) return false;      // telnet negotiation bytes etc.
    if (len < 159) line[len++] = (char)c;
    return false;
}

bool Console::readLine(char *outBuf, size_t n) {
    if (injTail != injHead) {                 // a line sent from the web page
        strncpy(outBuf, injQ[injTail], n - 1);
        outBuf[n - 1] = 0;
        injTail = (injTail + 1) % IQ;
        return true;
    }
    while (Serial.available() > 0) {
        if (feed(Serial.read(), usbLine, usbLen, usbCR, outBuf, n)) return true;
    }
    int c;
    while ((c = Net::readByte()) >= 0) {
        if (c == 255) {                       // telnet IAC: skip the 2 option bytes
            Net::readByte(); Net::readByte();
            continue;
        }
        if (feed(c, netLine, netLen, netCR, outBuf, n)) return true;
    }
    return false;
}

void Console::post(const char *s) {
    uint8_t nx = (qHead + 1) % QN;
    if (nx == qTail) return;                  // full: drop
    strncpy(msgQ[qHead], s, 159);
    msgQ[qHead][159] = 0;
    qHead = nx;
}

void Console::flushPosts() {
    while (qTail != qHead) {
        Console::printf("%s\n", msgQ[qTail]);
        qTail = (qTail + 1) % QN;
    }
}
