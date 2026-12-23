/*
 * Net.h - WiFi for the Furuta firmware.
 *
 *  - Joins your WiFi with the credentials the stock SMC firmware already saved
 *    (NVS namespace "smcwifi", same layout), so after flashing it simply comes up
 *    on the same network. 'wifi <ssid> <password>' over USB sets them if needed.
 *  - If it can't join within 20 s (or no network is set), it opens its own access
 *    point "SMC-Furuta-XXXX" (password "furuta123", address 192.168.4.1).
 *  - TCP port 23: text console. The same commands as the USB serial monitor
 *    (one client at a time; the newest connection wins).
 *  - UDP port 4210: live data. A client sends "sub" (and repeats it every few
 *    seconds); the board then streams data lines to that client.
 *  - Name on the network: smc-furuta.local (mDNS). Arduino IDE OTA upload
 *    ("smc-furuta" network port) works too; the motor stops during an update.
 */
#ifndef FURUTA_NET_H
#define FURUTA_NET_H

#include <Arduino.h>

// Same layout as the stock firmware's TransportWiFi WifiConfig (NVS "smcwifi"/"blob").
struct WifiConfig {
    uint8_t  enabled;
    char     ssid[33];
    char     password[64];
    char     token[33];
    uint16_t tcp_port;
};

namespace Net {
    void begin();
    void service();                         // call often (console task)
    bool setCredentials(const char *ssid, const char *pass);   // saves + reconnects
    void startAP();                         // force the access point
    void status(char *buf, size_t n);       // one line
    bool otaActive();

    // console over TCP
    bool clientConnected();
    int  readByte();                        // -1 if none
    void write(const char *s, size_t n);    // non-blocking, drops if the socket is full

    // UDP data
    bool subscribed();
    void sendData(const char *s, size_t n); // one datagram to the subscriber
}

#endif
