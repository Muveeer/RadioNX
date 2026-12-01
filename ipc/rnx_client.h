#pragma once
#include "rnx_ipc.h"
#ifdef __cplusplus
extern "C" {
#endif

Result rnxInitialize(void);   // connect к порту
void   rnxExit(void);
bool   rnxReady(void);

Result rnxGetApiVersion(u32* out);
Result rnxSetStation(const char* url);
Result rnxSetStationEx(const char* url, const RnxStationParams* p);
Result rnxStop(void);
Result rnxPause(void);
Result rnxResume(void);
Result rnxSetVolume(float v);
Result rnxGetStatus(RnxStatus* out);
Result rnxGetSamples(s16* buf, size_t frames);
Result rnxQuit(void);

// Запуск спящего сервиса через pm:shell (как у Switify/sys-tune 2.1)
Result rnxLaunchService(void);

#ifdef __cplusplus
}
#endif
