#include "ConfigStore.h"
#include <Preferences.h>

namespace {
    Preferences prefs;
    const char *NS       = "smc";
    const char *KEY_VER  = "cfgver";
    const char *KEY_BLOB = "cfgblob";
    const uint8_t CONFIG_BLOB_VERSION = 4;   // bumped: SmcConfig gained i2c_addr (v3 added encoder_at_output, v2 encoder_invert)
}

namespace ConfigStore {

bool load(SmcConfig &out) {
    out = smcDefaultConfig();
    if (!prefs.begin(NS, /*readOnly=*/true)) {
        return false;
    }
    uint8_t ver = prefs.getUChar(KEY_VER, 0);
    bool ok = false;
    if (ver == CONFIG_BLOB_VERSION) {
        SmcConfig tmp;
        size_t n = prefs.getBytes(KEY_BLOB, &tmp, sizeof(tmp));
        if (n == sizeof(tmp)) {
            out = tmp;
            ok = true;
        }
    }
    prefs.end();
    return ok;
}

bool save(const SmcConfig &cfg) {
    if (!prefs.begin(NS, /*readOnly=*/false)) {
        return false;
    }
    prefs.putUChar(KEY_VER, CONFIG_BLOB_VERSION);
    size_t n = prefs.putBytes(KEY_BLOB, &cfg, sizeof(cfg));
    prefs.end();
    return n == sizeof(cfg);
}

void resetToDefaults(SmcConfig &out) {
    if (prefs.begin(NS, /*readOnly=*/false)) {
        prefs.clear();
        prefs.end();
    }
    out = smcDefaultConfig();
}

} // namespace ConfigStore
