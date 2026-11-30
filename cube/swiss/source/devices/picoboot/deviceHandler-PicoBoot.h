/* deviceHandler-PicoBoot.h
	- PicoBoot modchip: its firmware and boot payload as files
 */

#ifndef DEVICE_HANDLER_PICOBOOT_H
#define DEVICE_HANDLER_PICOBOOT_H

#include "../deviceHandler.h"

extern DEVICEHANDLER_INTERFACE __device_picoboot;

// Sidebar text: firmware version, WiFi network (SSID) and IP address.
extern void deviceHandler_PicoBoot_infoText(const char **fw, const char **ssid, const char **ip);

#endif
