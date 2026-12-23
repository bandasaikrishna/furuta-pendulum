/*
 * ConfigStore.h — persist SmcConfig to NVS (ESP32 Preferences).
 *
 * The whole SmcConfig struct is stored as one blob under a version key, so
 * adding fields later only requires bumping CONFIG_BLOB_VERSION (older blobs
 * are ignored and factory defaults are used until the host re-saves).
 */
#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include "Config.h"

namespace ConfigStore {
    // Load saved config into `out`; returns false (and fills defaults) if none/stale.
    bool load(SmcConfig &out);
    // Persist config to NVS. Returns true on success.
    bool save(const SmcConfig &cfg);
    // Erase saved config and return factory defaults in `out`.
    void resetToDefaults(SmcConfig &out);
}

#endif // CONFIG_STORE_H
