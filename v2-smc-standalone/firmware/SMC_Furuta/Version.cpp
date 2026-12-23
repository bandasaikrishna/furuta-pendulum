#include "Version.h"

__attribute__((used))
static const char kVersionTag[] = "SMC-FW-VERSION:" FURUTA_SMC_TAG_VERSION;

const char *furutaVersionTag() {
    // read through a volatile pointer so the tagged string stays in the image
    const char *volatile p = kVersionTag;
    return p + 15;
}
