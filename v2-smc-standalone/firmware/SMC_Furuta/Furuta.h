#ifndef FURUTA_H
#define FURUTA_H

namespace Furuta {
    void begin();         // hardware, settings, WiFi, control task
    void consoleLoop();   // runs forever (console / WiFi / telemetry task)
}

#endif
