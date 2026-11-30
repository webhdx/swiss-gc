/* deviceHandler-PicoBoot.c
	- PicoBoot modchip: its firmware and boot payload as files, through libpicoboot
	  (info block: what is where in the Pico's flash; flash window: reading it)
 */

#ifdef PICOBOOT

#include <stdlib.h>
#include <string.h>
#include <picoboot.h>
#include "deviceHandler-PicoBoot.h"
#include "swiss.h"
#include "main.h"
#include "bba.h"

static picoboot_info pbInfo;

static char ssidText[33];
static char ipText[16];

enum { PB_FILE_VOID = 0, PB_FILE_FIRMWARE, PB_FILE_PAYLOAD, PB_NUM_FILES };
static char *pbFileNames[PB_NUM_FILES] = { NULL, "/picoboot.bin", "/payload.bin" };

file_handle initial_PicoBoot = {
	.name     = "picoboot:/",
	.fileType = IS_DIR,
	.device   = &__device_picoboot,
};

static u32 pb_file_base(int file) {
	return file == PB_FILE_PAYLOAD ? pbInfo.payload_offset : 0;
}

static u32 pb_file_size(int file) {
	return file == PB_FILE_PAYLOAD ? pbInfo.payload_bytes : file == PB_FILE_FIRMWARE ? pbInfo.fw_bytes : 0;
}

void deviceHandler_PicoBoot_infoText(const char **fw, const char **ssid, const char **ip) {
	if (net_initialized && bba_localip.s_addr != INADDR_ANY)
		inet_ntoa_r(bba_localip, ipText, sizeof(ipText));
	else
		strcpy(ipText, "-");
	*fw = pbInfo.fw;
	*ssid = ssidText;
	*ip = ipText;
}

bool deviceHandler_PicoBoot_test();

device_info* deviceHandler_PicoBoot_info(file_handle* file) {
	return NULL;
}

s32 deviceHandler_PicoBoot_init(file_handle* file) {
	picoboot_wifi_status_t status;

	if (!deviceHandler_PicoBoot_test())
		return ENODEV;

	strcpy(ssidText, "-");
	if ((pbInfo.devices & PICOBOOT_INFO_DEV_WIFI) && picoboot_wifi_status(&status) == PICOBOOT_WIFI_ST_OK &&
		status.ssid_len && status.ssid_len <= 32) {
		memcpy(ssidText, status.ssid, status.ssid_len);
		ssidText[status.ssid_len] = '\0';
	}
	return 0;
}

s32 deviceHandler_PicoBoot_readDir(file_handle* ffile, file_handle** dir, u32 type) {
	if (type != -1) return -1;

	int i = PB_FILE_VOID;
	*dir = calloc(PB_NUM_FILES, sizeof(file_handle));
	concat_path((*dir)[i].name, ffile->name, "..");
	(*dir)[i].fileType = IS_SPECIAL;
	(*dir)[i].device   = ffile->device;

	for (i = PB_FILE_FIRMWARE; i < PB_NUM_FILES; i++) {
		concat_path((*dir)[i].name, ffile->name, pbFileNames[i]);
		(*dir)[i].fileBase = i;
		(*dir)[i].size     = pb_file_size(i);
		(*dir)[i].fileType = IS_FILE;
		(*dir)[i].device   = ffile->device;
	}
	return PB_NUM_FILES;
}

s32 deviceHandler_PicoBoot_statFile(file_handle* file) {
	for (int i = PB_FILE_FIRMWARE; i < PB_NUM_FILES; i++) {
		if (endsWith(file->name, pbFileNames[i])) {
			file->fileBase = i;
			file->size     = pb_file_size(i);
			file->fileType = IS_FILE;
			return 0;
		}
	}
	return -1;
}

s64 deviceHandler_PicoBoot_seekFile(file_handle* file, s64 where, u32 type) {
	if (type == DEVICE_HANDLER_SEEK_SET) file->offset = where;
	else if (type == DEVICE_HANDLER_SEEK_CUR) file->offset = file->offset + where;
	else if (type == DEVICE_HANDLER_SEEK_END) file->offset = file->size + where;
	return file->offset;
}

s32 deviceHandler_PicoBoot_readFile(file_handle* file, void* buffer, u32 length) {
	if (file->fileType != IS_FILE) {
		if (deviceHandler_PicoBoot_statFile(file))
			return -1;
	}
	if (file->offset >= file->size)
		return 0;

	length = MIN(length, file->size - file->offset);
	s32 ret = picoboot_flash_read(pb_file_base(file->fileBase) + file->offset, buffer, length);
	if (ret > 0)
		file->offset += ret;
	return ret;
}

s32 deviceHandler_PicoBoot_closeFile(file_handle* file) {
	return 0;
}

s32 deviceHandler_PicoBoot_deinit(file_handle* file) {
	return 0;
}

bool deviceHandler_PicoBoot_test() {
	return picoboot_get_info(&pbInfo) && pbInfo.flash_ver == PICOBOOT_FLASH_VERSION;
}

DEVICEHANDLER_INTERFACE __device_picoboot = {
	.deviceUniqueId = DEVICE_ID_P,
	.hwName = "PicoBoot",
	.deviceName = "PicoBoot",
	.deviceDescription = "PicoBoot firmware and boot payload",
	.deviceTexture = {TEX_PICOBOOT, 64, 84, 64, 84},
	.features = FEAT_READ,
	.location = LOC_SYSTEM,
	.initial = &initial_PicoBoot,
	.test = deviceHandler_PicoBoot_test,
	.info = deviceHandler_PicoBoot_info,
	.init = deviceHandler_PicoBoot_init,
	.readDir = deviceHandler_PicoBoot_readDir,
	.statFile = deviceHandler_PicoBoot_statFile,
	.seekFile = deviceHandler_PicoBoot_seekFile,
	.readFile = deviceHandler_PicoBoot_readFile,
	.closeFile = deviceHandler_PicoBoot_closeFile,
	.deinit = deviceHandler_PicoBoot_deinit,
};

#endif
