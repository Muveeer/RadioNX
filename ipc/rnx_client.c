#include "rnx_client.h"
#include <string.h>

static Service g_rnx;
static bool    g_ready = false;

Result rnxInitialize(void) {
    if (g_ready) return 0;
    Result rc = smGetService(&g_rnx, RNX_PORT);   // вместо svcConnectToNamedPort + serviceCreate
    if (R_SUCCEEDED(rc)) g_ready = true;
    return rc;
}

void rnxExit(void) {
    if (g_ready) { serviceClose(&g_rnx); g_ready = false; }
}

bool rnxReady(void) { return g_ready; }

Result rnxGetApiVersion(u32* out) {
    if (!g_ready || !out) return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    u32 v = 0;
    Result rc = serviceDispatchOut(&g_rnx, RnxCmd_GetApiVersion, v);
    if (R_SUCCEEDED(rc) && out) *out = v;
    return rc;
}

Result rnxSetStation(const char* url) {
    if (!g_ready || !url || !url[0]) return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    return serviceDispatch(&g_rnx, RnxCmd_SetStation,
        .buffer_attrs = { SfBufferAttr_In | SfBufferAttr_HipcMapAlias },
        .buffers = {{ url, strlen(url) }}, );
}

Result rnxSetStationEx(const char* url, const RnxStationParams* p) {
    return serviceDispatchIn(&g_rnx, RnxCmd_SetStationEx, *p,
        .buffer_attrs = { SfBufferAttr_In | SfBufferAttr_HipcMapAlias },
        .buffers = {{ url, strlen(url) }}, );
}

Result rnxStop(void)   { return g_ready ? serviceDispatch(&g_rnx, RnxCmd_Stop) : MAKERESULT(Module_Libnx, LibnxError_BadInput); }
Result rnxPause(void)  { return g_ready ? serviceDispatch(&g_rnx, RnxCmd_Pause) : MAKERESULT(Module_Libnx, LibnxError_BadInput); }
Result rnxResume(void) { return g_ready ? serviceDispatch(&g_rnx, RnxCmd_Resume) : MAKERESULT(Module_Libnx, LibnxError_BadInput); }
Result rnxQuit(void)   { return g_ready ? serviceDispatch(&g_rnx, RnxCmd_Quit) : MAKERESULT(Module_Libnx, LibnxError_BadInput); }

Result rnxSetVolume(float v) {
    if (!g_ready) return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    return serviceDispatchIn(&g_rnx, RnxCmd_SetVolume, v);
}

Result rnxGetStatus(RnxStatus* out) {
    if (!g_ready || !out) return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    return serviceDispatch(&g_rnx, RnxCmd_GetStatus,
        .buffer_attrs = { SfBufferAttr_Out | SfBufferAttr_HipcMapAlias },
        .buffers = {{ out, sizeof(*out) }}, );
}

Result rnxGetSamples(s16* buf, size_t frames) {
    if (!g_ready || !buf || frames == 0 || frames > RNX_SAMPLES)
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    return serviceDispatch(&g_rnx, RnxCmd_GetSamples,
        .buffer_attrs = { SfBufferAttr_Out | SfBufferAttr_HipcMapAlias },
        .buffers = {{ buf, frames * sizeof(s16) }}, );
}

Result rnxLaunchService(void) {
    u64 pid = 0;
    NcmProgramLocation loc = { .program_id = RNX_TID, .storageID = NcmStorageId_None };
    Result rc = pmshellInitialize();
    if (R_FAILED(rc)) return rc;
    // If already running, launch can fail; the caller still checks the named port.
    rc = pmshellLaunchProgram(0, &loc, &pid);
    pmshellExit();
    return rc;
}
