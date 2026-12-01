#pragma once
#include <switch.h>
#ifdef __cplusplus
extern "C" {
#endif

#define RNX_PORT        "radionx"          // именованный порт, <=8 символов
#define RNX_API_VERSION 2u
#define RNX_TID         0x4200000000524E58ULL  // "RNX"
#define RNX_SAMPLES     1024

enum RnxCmd {
    RnxCmd_GetApiVersion = 0,   // out: u32
    RnxCmd_SetStation    = 1,   // in-buffer: URL
    RnxCmd_Stop          = 2,
    RnxCmd_Pause         = 3,
    RnxCmd_Resume        = 4,
    RnxCmd_SetVolume     = 5,   // in: float
    RnxCmd_SetStationEx  = 6,   // in-buffer URL + in-data RnxStationParams
    RnxCmd_GetStatus     = 10,  // out-buffer: RnxStatus
    RnxCmd_GetSamples    = 11,  // out-buffer: s16[RNX_SAMPLES]
    RnxCmd_Quit          = 50,
};

enum RnxState {
    RNX_STOPPED = 0, RNX_BUFFERING = 1, RNX_PLAYING = 2,
    RNX_PAUSED = 3, RNX_FAILED = 4
};

typedef struct {
    s64 byte_offset;    // начальный байтовый offset (посчитан приложением)
    s64 seek_sec;       // позиция в секундах
    s64 dur_sec;        // длительность файла (0 = обычный поток)
    s64 bytes_per_sec;  // size/len для пересчёта при зацикливании
    u32 flags;          // bit0 = pseudo-live (зациклить файл)
    u32 pad;
} RnxStationParams;

// Только фиксированные типы (ABI-стабильность, урок Switify).
// Передаётся через HIPC-буфер, а не payload (payload ограничен ~224 байт).
typedef struct {
    u32  state;        // RnxState
    u32  sample_rate;  // исходная частота потока
    float volume;
    u32  buffer_ms;    // заполненность ring
    char title[128];   // ICY StreamTitle
    char url[256];
    char err[96];
} RnxStatus;

#ifdef __cplusplus
}
#endif
