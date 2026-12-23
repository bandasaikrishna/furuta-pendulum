#ifndef FURUTA_VERSION_H
#define FURUTA_VERSION_H

// Release file: SMC_Furuta_fw_v<FURUTA_FW_VERSION>.bin
#define FURUTA_FW_VERSION "1.2.5"

// The SMC app's Firmware page looks for "SMC-FW-VERSION:" inside a .bin before it
// flashes it. This build carries the stock version it is based on plus "-furuta".
#define FURUTA_SMC_TAG_VERSION "1.4.0-furuta-" FURUTA_FW_VERSION

const char *furutaVersionTag();

#endif
