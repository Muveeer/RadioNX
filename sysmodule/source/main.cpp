#include <switch.h>
#include <cstring>
#include <cstddef>
#include "rnx_ipc.h"

#ifndef R_ABORT_UNLESS
#define R_ABORT_UNLESS(expr) do { \
    const Result _rnx_result = (expr); \
    if (R_FAILED(_rnx_result)) diagAbortWithResult(_rnx_result); \
} while (0)
#endif

namespace engine {
    void Init();
    void Shutdown();
    bool ShouldRun();
    bool IsPaused();
    u32 State();
    bool RingReady();
    size_t RingRead(u8* dst, size_t want);
    void NetThread(void*);
    void SetUrl(const char* url, size_t len);
    void SetUrlEx(const char* url, size_t len, const RnxStationParams* p);
    void Stop();
    void Pause();
    void Resume();
    void SetVolume(float v);
    void GetStatus(RnxStatus* out);
    void GetSamples(s16* out, size_t n);
}

// ---- серверный цикл по паттерну nxExt (Beer-ware rev42, sys-clk authors) ----
// Адаптация: один поток, sm-сервис "radionx", CMIF через libnx hipc/cmif.

extern "C" {
u32 __nx_applet_type = AppletType_None;
u32 __nx_fs_num_sessions = 1;

void __libnx_initheap(void) {
    static char heap[1024 * 1280];   // 1.25 MB: dr_mp3 + сокеты + malloc
    extern char* fake_heap_start; extern char* fake_heap_end;   // libnx объявляет их как char*
    fake_heap_start = heap; fake_heap_end = heap + sizeof(heap);
}

void __appInit(void) {
    R_ABORT_UNLESS(smInitialize());          // sm остаётся живым на всё время работы!
    R_ABORT_UNLESS(setsysInitialize());
    SetSysFirmwareVersion fw;
    R_ABORT_UNLESS(setsysGetFirmwareVersion(&fw));
    hosversionSet(MAKEHOSVERSION(fw.major, fw.minor, fw.micro));
    setsysExit();
    R_ABORT_UNLESS(fsInitialize());
    R_ABORT_UNLESS(fsdevMountSdmc());
    // Урок Switify: 2 BSD-сессии, UDP off, Applet pool -> N64 NSO не виснет
    SocketInitConfig sc = {
        .tcp_tx_buf_size = 0x8000, .tcp_rx_buf_size = 0x8000,
        .tcp_tx_buf_max_size = 0x20000, .tcp_rx_buf_max_size = 0x20000,
        .udp_tx_buf_size = 0, .udp_rx_buf_size = 0,
        .sb_efficiency = 2, .num_bsd_sessions = 2,
        .bsd_service_type = BsdServiceType_User,
    };
    R_ABORT_UNLESS(socketInitialize(&sc));
    R_ABORT_UNLESS(sslInitialize(1));
    R_ABORT_UNLESS(audoutInitialize());
    audoutSetAudioOutVolume(0.8f);
    // НИКАКОГО smExit() здесь — он нужен для smRegisterServiceCmif в main()
}

void __appExit(void) {
    audoutExit(); sslExit(); socketExit();
    fsdevUnmountAll(); fsExit();
    smExit();                                // закрываем sm в самом конце
}
} // extern "C"

// ---------------- audout ----------------
namespace {
constexpr u32 FRAMES = 2048, NBUF = 4;
constexpr size_t POOL_BYTES = FRAMES * 2 * sizeof(s16);   // 8192
alignas(0x1000) s16 g_pool[NBUF][FRAMES * 2];
AudioOutBuffer g_buf[NBUF];

void AudioThread(void*) {
    for (u32 i = 0; i < NBUF; i++) {
        g_buf[i].buffer = g_pool[i];
        g_buf[i].buffer_size = POOL_BYTES;
        g_buf[i].next = nullptr;
    }
    bool started = false;
    u64 idleSince = 0;
    while (engine::ShouldRun()) {
        if (!started) {
            if (!engine::RingReady()) { svcSleepThread(20'000'000); continue; }
            bool ok = true;
            for (u32 i = 0; i < NBUF; i++) {
                size_t got = engine::RingRead((u8*)g_pool[i], POOL_BYTES);
                if (got < POOL_BYTES) memset((u8*)g_pool[i] + got, 0, POOL_BYTES - got);
                g_buf[i].data_size = POOL_BYTES;
                if (R_FAILED(audoutAppendAudioOutBuffer(&g_buf[i]))) { ok = false; break; }
            }
            if (!ok || R_FAILED(audoutStartAudioOut())) break;
            started = true; idleSince = 0;
        }
        AudioOutBuffer* b = nullptr; u32 released = 0;
        if (R_FAILED(audoutWaitPlayFinish(&b, &released, UINT64_MAX))) break;
        size_t got = engine::IsPaused() ? 0 : engine::RingRead((u8*)b->buffer, POOL_BYTES);
        if (got < POOL_BYTES) memset((u8*)b->buffer + got, 0, POOL_BYTES - got);
        b->data_size = POOL_BYTES; b->next = nullptr;
        if (R_FAILED(audoutAppendAudioOutBuffer(b))) break;
        if (engine::State() == RNX_STOPPED && got == 0) {
            if (idleSince == 0) idleSince = armGetSystemTick();
            else if (armGetSystemTick() - idleSince > 2ULL * 19'200'000ULL) {
                audoutStopAudioOut();
                started = false; idleSince = 0;
            }
        } else idleSince = 0;
    }
    audoutStopAudioOut();
}

// ---------------- IPC ----------------
Handle g_port = INVALID_HANDLE;
Handle g_sessions[2] = { INVALID_HANDLE, INVALID_HANDLE };
bool   g_running = true;

Result handleRequest(u8* base) {
    HipcParsedRequest hipc = hipcParseRequest(base);

    auto respond = [&](Result r, const void* data, size_t sz) {
        HipcRequest resp = hipcMakeRequestInline(base,
            .type = CmifCommandType_Request,
            .num_data_words = (u32)((sizeof(CmifOutHeader) + sz + 0x10) / 4));
        CmifOutHeader* oh = (CmifOutHeader*)cmifGetAlignedDataStart(resp.data_words, base);
        oh->magic = CMIF_OUT_HEADER_MAGIC; oh->version = 0; oh->result = r; oh->token = 0;
        if (data && sz) memcpy(oh + 1, data, sz);
    };

    if (hipc.meta.type == CmifCommandType_Close) { respond(0, nullptr, 0); return 0; }
    if (hipc.meta.type != CmifCommandType_Request) { respond(MAKERESULT(Module_Libnx, LibnxError_BadInput), nullptr, 0); return 0; }

    CmifInHeader* ih = (CmifInHeader*)cmifGetAlignedDataStart(hipc.data.data_words, base);
    if (ih->magic != CMIF_IN_HEADER_MAGIC) { respond(MAKERESULT(Module_Libnx, LibnxError_BadInput), nullptr, 0); return 0; }
    u32 cmd = ih->command_id;
    size_t dataSize = hipc.meta.num_data_words * 4;
    void* data = (dataSize > sizeof(CmifInHeader)) ? (ih + 1) : nullptr;

    switch (cmd) {
        case RnxCmd_GetApiVersion: { u32 v = RNX_API_VERSION; respond(0, &v, sizeof(v)); return 0; }
        case RnxCmd_SetStation:
            if (hipc.meta.num_send_buffers >= 1) {
                engine::SetUrl((const char*)hipcGetBufferAddress(hipc.data.send_buffers),
                               hipcGetBufferSize(hipc.data.send_buffers));
                respond(0, nullptr, 0); return 0;
            }
            break;
        case RnxCmd_SetStationEx:
            if (hipc.meta.num_send_buffers >= 1 && data) {
                engine::SetUrlEx((const char*)hipcGetBufferAddress(hipc.data.send_buffers),
                                 hipcGetBufferSize(hipc.data.send_buffers),
                                 (const RnxStationParams*)data);
                respond(0, nullptr, 0); return 0;
            }
            break;
        case RnxCmd_Stop:   engine::Stop();   respond(0, nullptr, 0); return 0;
        case RnxCmd_Pause:  engine::Pause();  respond(0, nullptr, 0); return 0;
        case RnxCmd_Resume: engine::Resume(); respond(0, nullptr, 0); return 0;
        case RnxCmd_SetVolume:
            if (data) engine::SetVolume(*(float*)data);
            respond(0, nullptr, 0); return 0;
        case RnxCmd_GetStatus:
            if (hipc.meta.num_recv_buffers >= 1) {
                void* b = hipcGetBufferAddress(hipc.data.recv_buffers);
                if (hipcGetBufferSize(hipc.data.recv_buffers) >= sizeof(RnxStatus)) {
                    engine::GetStatus((RnxStatus*)b); respond(0, nullptr, 0); return 0;
                }
            }
            break;
        case RnxCmd_GetSamples:
            if (hipc.meta.num_recv_buffers >= 1) {
                void* b = hipcGetBufferAddress(hipc.data.recv_buffers);
                size_t sz = hipcGetBufferSize(hipc.data.recv_buffers);
                engine::GetSamples((s16*)b, sz / sizeof(s16));
                respond(0, nullptr, 0); return 0;
            }
            break;
        case RnxCmd_Quit: g_running = false; respond(0, nullptr, 0); return 0;
    }
    respond(MAKERESULT(Module_Libnx, LibnxError_BadInput), nullptr, 0);
    return 0;
}

void ServerLoop() {
    while (g_running) {
        Handle handles[3]; u32 count = 0;
        handles[count++] = g_port;
        for (u32 i = 0; i < 2; i++) if (g_sessions[i] != INVALID_HANDLE) handles[count++] = g_sessions[i];
        s32 idx = -1;
        Result rc = svcWaitSynchronization(&idx, handles, count, UINT64_MAX);
        if (R_FAILED(rc)) break;
        if (idx == 0) {
            Handle s = INVALID_HANDLE;
            if (R_SUCCEEDED(svcAcceptSession(&s, g_port))) {
                bool stored = false;
                for (u32 i = 0; i < 2; i++) {
                    if (g_sessions[i] == INVALID_HANDLE) { g_sessions[i] = s; stored = true; break; }
                }
                if (!stored) svcCloseHandle(s);
            }
        } else {
            Handle sess = handles[idx];
            s32 unused;
            rc = svcReplyAndReceive(&unused, &sess, 1, INVALID_HANDLE, UINT64_MAX);
            if (R_SUCCEEDED(rc)) {
                handleRequest((u8*)armGetTls());
                rc = svcReplyAndReceive(&unused, &sess, 0, sess, 0);
                if (rc == KERNELRESULT(TimedOut)) rc = 0;
            }
            if (R_FAILED(rc)) {
                for (u32 i = 0; i < 2; i++) if (g_sessions[i] == sess) { svcCloseHandle(sess); g_sessions[i] = INVALID_HANDLE; }
            }
        }
    }
}
} // anonymous

int main() {
    engine::Init();

    // на случай перезапуска после краша: снять старую регистрацию (не страшно, если её нет)
    smUnregisterServiceCmif(smEncodeName(RNX_PORT));
    R_ABORT_UNLESS(smRegisterServiceCmif(&g_port, smEncodeName(RNX_PORT), false, 2));

    Thread audio, net;
    alignas(0x1000) static u8 audioStack[0x4000], netStack[0x10000];   // netStack 64 KB (было 0x8000)
    R_ABORT_UNLESS(threadCreate(&audio, AudioThread, nullptr, audioStack, sizeof(audioStack), 0x2C, -2));
    R_ABORT_UNLESS(threadCreate(&net, engine::NetThread, nullptr, netStack, sizeof(netStack), 0x30, -2));
    R_ABORT_UNLESS(threadStart(&audio));
    R_ABORT_UNLESS(threadStart(&net));

    ServerLoop();

    engine::Shutdown();
    threadWaitForExit(&audio); threadWaitForExit(&net);
    threadClose(&audio); threadClose(&net);
    for (u32 i = 0; i < 2; i++) if (g_sessions[i] != INVALID_HANDLE) svcCloseHandle(g_sessions[i]);
    svcCloseHandle(g_port);
    smUnregisterServiceCmif(smEncodeName(RNX_PORT));
    return 0;
}