#include "Net.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <lwip/sockets.h>

extern void furutaStopForOta();            // Furuta.cpp

static const uint16_t CONSOLE_PORT = 23;
static const uint16_t DATA_PORT    = 4210;
static const uint32_t JOIN_TIMEOUT_MS = 20000;
static const uint32_t SUB_TIMEOUT_MS  = 6000;
static const char *HOSTNAME = "smc-furuta";
static const char *AP_PASS  = "furuta123";

static WifiConfig cfg;
static WiFiServer server(CONSOLE_PORT);
static WiFiClient client;
static WiFiUDP udp;
static bool serverUp = false, mdnsUp = false, otaUp = false, apUp = false, udpUp = false;
static uint32_t joinStart = 0;
static volatile bool otaBusy = false;
static IPAddress subIp;
static uint16_t subPort = 0;
static uint32_t subSeen = 0;
static SemaphoreHandle_t txMux;

static void loadCfg() {
    memset(&cfg, 0, sizeof(cfg));
    cfg.tcp_port = 3333;
    Preferences p;
    if (p.begin("smcwifi", true)) {
        if (p.getBytes("blob", &cfg, sizeof(cfg)) != sizeof(cfg)) { memset(&cfg, 0, sizeof(cfg)); cfg.tcp_port = 3333; }
        p.end();
    }
}

static void saveCfg() {
    Preferences p;
    if (p.begin("smcwifi", false)) { p.putBytes("blob", &cfg, sizeof(cfg)); p.end(); }
}

static void keepAlive(WiFiClient &c) {
    int fd = c.fd();
    if (fd < 0) return;
    int on = 1, idle = 3, intvl = 1, cnt = 3;
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
}

static void startSTA() {
    WiFi.mode(apUp ? WIFI_AP_STA : WIFI_STA);
    WiFi.setSleep(false);                       // steady latency
    WiFi.setHostname(HOSTNAME);
    WiFi.begin(cfg.ssid, cfg.password);
    joinStart = millis();
}

void Net::startAP() {
    if (apUp) return;
    char name[32];
    uint8_t mac[6];
    WiFi.macAddress(mac);
    snprintf(name, sizeof name, "SMC-Furuta-%02X%02X", mac[4], mac[5]);
    WiFi.mode(cfg.enabled && cfg.ssid[0] ? WIFI_AP_STA : WIFI_AP);
    WiFi.setSleep(false);
    WiFi.softAP(name, AP_PASS);
    apUp = true;
    Serial.printf("# WiFi access point \"%s\" (password %s), address %s\n", name, AP_PASS,
                  WiFi.softAPIP().toString().c_str());
}

static void startServices() {
    if (!serverUp) { server.begin(); server.setNoDelay(true); serverUp = true; }
    if (!udpUp) { udp.begin(DATA_PORT); udpUp = true; }
    if (!otaUp) {
        // ArduinoOTA also starts mDNS (smc-furuta.local) and announces the board to
        // the Arduino IDE as a network port.
        ArduinoOTA.setHostname(HOSTNAME);
        if (cfg.token[0]) ArduinoOTA.setPassword(cfg.token);
        ArduinoOTA.onStart([]() { otaBusy = true; furutaStopForOta(); });
        ArduinoOTA.onEnd([]() { otaBusy = false; });
        ArduinoOTA.onError([](ota_error_t) { otaBusy = false; });
        ArduinoOTA.begin();
        otaUp = true;
    }
    if (!mdnsUp) {
        MDNS.addService("telnet", "tcp", CONSOLE_PORT);
        mdnsUp = true;
    }
}

void Net::begin() {
    txMux = xSemaphoreCreateMutex();
    loadCfg();
    WiFi.persistent(false);
    if (cfg.enabled && cfg.ssid[0]) {
        Serial.printf("# WiFi: joining \"%s\" (saved by the SMC firmware) ...\n", cfg.ssid);
        startSTA();
    } else {
        Serial.println("# WiFi: no network saved -> access point. Use 'wifi <ssid> <password>' over USB to join yours.");
        startAP();
        startServices();
    }
}

void Net::service() {
    static bool wasUp = false;
    bool up = WiFi.status() == WL_CONNECTED;
    if (up && !wasUp) {
        Serial.printf("# WiFi connected: %s  (console: telnet %s 23, or %s.local)\n",
                      WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str(), HOSTNAME);
        startServices();
    }
    if (!up && wasUp) Serial.println("# WiFi connection lost, retrying ...");
    wasUp = up;
    if (!up && !apUp && cfg.enabled && cfg.ssid[0] && millis() - joinStart > JOIN_TIMEOUT_MS) {
        Serial.printf("# WiFi: could not join \"%s\" in %lu s\n", cfg.ssid, (unsigned long)(JOIN_TIMEOUT_MS / 1000));
        startAP();                               // keeps trying the network in the background
        startServices();
    }
    if (!serverUp) return;

    if (otaUp) ArduinoOTA.handle();

    WiFiClient c = server.accept();
    if (c) {
        if (client) client.stop();
        client = c;
        client.setNoDelay(true);
        keepAlive(client);
        const char *hello = "# SMC Furuta console. Type help for commands.\r\n";
        client.write((const uint8_t *)hello, strlen(hello));
    }

    int n = udp.parsePacket();
    while (n > 0) {
        char buf[16] = {0};
        udp.read(buf, sizeof(buf) - 1);
        if (strncmp(buf, "sub", 3) == 0) {
            subIp = udp.remoteIP(); subPort = udp.remotePort(); subSeen = millis();
        } else if (strncmp(buf, "unsub", 5) == 0) {
            subPort = 0;
        }
        n = udp.parsePacket();
    }
}

bool Net::otaActive() { return otaBusy; }
bool Net::clientConnected() { return client && client.connected(); }

int Net::readByte() {
    if (!client || !client.connected() || client.available() <= 0) return -1;
    return client.read();
}

void Net::write(const char *s, size_t n) {
    if (!client || !client.connected()) return;
    xSemaphoreTake(txMux, portMAX_DELAY);
    int fd = client.fd();
    if (fd >= 0) {
        fd_set w;
        FD_ZERO(&w);
        FD_SET(fd, &w);
        struct timeval tv = {0, 0};
        if (select(fd + 1, nullptr, &w, nullptr, &tv) > 0) client.write((const uint8_t *)s, n);
    }
    xSemaphoreGive(txMux);
}

bool Net::subscribed() { return subPort != 0 && millis() - subSeen < SUB_TIMEOUT_MS; }

void Net::sendData(const char *s, size_t n) {
    if (!subscribed()) return;
    udp.beginPacket(subIp, subPort);
    udp.write((const uint8_t *)s, n);
    udp.endPacket();
}

bool Net::setCredentials(const char *ssid, const char *pass) {
    if (!ssid || !ssid[0] || strlen(ssid) > 32 || strlen(pass) > 63) return false;
    strncpy(cfg.ssid, ssid, sizeof(cfg.ssid) - 1);
    cfg.ssid[sizeof(cfg.ssid) - 1] = 0;
    strncpy(cfg.password, pass, sizeof(cfg.password) - 1);
    cfg.password[sizeof(cfg.password) - 1] = 0;
    cfg.enabled = 1;
    if (!cfg.tcp_port) cfg.tcp_port = 3333;
    saveCfg();
    WiFi.disconnect(false);
    delay(50);
    startSTA();
    return true;
}

void Net::status(char *buf, size_t n) {
    char sta[64] = "not connected";
    if (WiFi.status() == WL_CONNECTED)
        snprintf(sta, sizeof sta, "%s (%d dBm)", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
    snprintf(buf, n, "WiFi \"%s\": %s | AP: %s | console client: %s | data: %s",
             cfg.ssid[0] ? cfg.ssid : "-", sta, apUp ? WiFi.softAPIP().toString().c_str() : "off",
             clientConnected() ? client.remoteIP().toString().c_str() : "none",
             subscribed() ? subIp.toString().c_str() : "no subscriber");
}
