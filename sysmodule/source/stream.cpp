#include <switch.h>
#include "rnx_ipc.h"
#include <sys/socket.h>
#include <sys/stat.h>
#include <netdb.h>
#include <unistd.h>
#include <poll.h>
#include <fcntl.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <cerrno>
#include <mutex>
#include <atomic>
#include <strings.h>
#include <sys/time.h>

#define DR_MP3_IMPLEMENTATION
#include "dr_mp3.h"

namespace engine {
namespace {

void logf(const char* fmt, ...) {
    FILE* f = fopen("sdmc:/switch/RadioNX/data/bg.log", "a");
    if (!f) return;
    va_list ap; va_start(ap, fmt); vfprintf(f, fmt, ap); va_end(ap);
    fputc('\n', f); fclose(f);
}

std::mutex g_mtx;
std::atomic<bool> g_running{true};
bool    g_paused    = false;
bool    g_hasUrl    = false;
u32     g_urlGen    = 0;
char    g_url[256]  = {};
char    g_urlList[1024] = {};
float   g_volume    = 0.8f;
u32     g_state     = RNX_STOPPED;
u32     g_srcRate   = 48000;
char    g_title[128]= {};
char    g_err[96]   = {};
u32     g_liveFlags = 0;
s64     g_seekSec   = 0;
s64     g_durSec    = 0;
s64     g_bps       = 0;
s64     g_byteOff   = 0;

void setState(u32 s) { std::lock_guard<std::mutex> lk(g_mtx); g_state = s; }
void setErr(const char* e) {
    std::lock_guard<std::mutex> lk(g_mtx);
    snprintf(g_err, sizeof(g_err), "%s", e);
    g_state = RNX_FAILED;
    logf("err: %s", e);
}

constexpr size_t RING_BYTES = 48000 * 2 * 2 * 2;
std::mutex g_ringMtx;
u8     g_ring[RING_BYTES];
size_t g_head = 0, g_tail = 0, g_used = 0;
size_t ringUsed() { std::lock_guard<std::mutex> lk(g_ringMtx); return g_used; }

bool ringWrite(const u8* d, size_t n, u32 generation) {
    while (n > 0 && g_running) {
        bool paused = false;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            if (!g_hasUrl || g_urlGen != generation) return false;
            paused = g_paused;
        }
        if (paused) { svcSleepThread(10'000'000); continue; }
        size_t k = 0;
        {
            std::lock_guard<std::mutex> lk(g_ringMtx);
            size_t free = RING_BYTES - g_used;
            k = n < free ? n : free;
            for (size_t i = 0; i < k; i++) { g_ring[g_head] = d[i]; g_head = (g_head + 1) % RING_BYTES; }
            g_used += k;
        }
        d += k; n -= k;
        if (n > 0 && k == 0) svcSleepThread(5'000'000);
    }
    return n == 0;
}
void ringClear() { std::lock_guard<std::mutex> lk(g_ringMtx); g_head = g_tail = g_used = 0; }

std::mutex g_monMtx;
s16    g_mon[RNX_SAMPLES] = {};
size_t g_monPos = 0;
u64    g_monFrame = 0;
void monitorWrite(const s16* stereo, size_t frames) {
    std::lock_guard<std::mutex> lk(g_monMtx);
    for (size_t i = 0; i < frames; i++) {
        if ((g_monFrame++ & 1) == 0) {
            s32 l = stereo[2*i], r = stereo[2*i+1];
            g_mon[g_monPos] = (s16)((l + r) >> 1);
            g_monPos = (g_monPos + 1) % RNX_SAMPLES;
        }
    }
}

struct Resamp {
    double step = 1.0, frac = 0.0;
    s16 pL = 0, pR = 0;
    bool has = false;
    void init(u32 sr) { step = (double)sr / 48000.0; frac = 0; has = false; }
    size_t run(const s16* in, size_t n, int ch, s16* out, size_t cap) {
        size_t o = 0;
        for (size_t i = 0; i < n; i++) {
            s16 cL = ch == 1 ? in[i] : in[2*i];
            s16 cR = ch == 1 ? in[i] : in[2*i+1];
            if (!has) { pL = cL; pR = cR; has = true; continue; }
            while (frac < 1.0 && o < cap) {
                out[2*o]   = (s16)(pL + (cL - pL) * frac);
                out[2*o+1] = (s16)(pR + (cR - pR) * frac);
                o++; frac += step;
            }
            frac -= 1.0; pL = cL; pR = cR;
        }
        return o;
    }
};

struct HttpStream {
    int  sock = -1;
    bool tls = false;
    bool tlsNonBlock = false;
    SslContext ctx{};
    SslConnection conn{};
    int  metaInt = 0, untilMeta = 0;
    bool chunked = false;
    int  chunkRemain = 0;
    bool chunkStart = true;
};

void httpClose(HttpStream* hs);

bool parseUrl(const char* url, char* host, size_t hostSz, int* port, char* path, size_t pathSz, bool* https) {
    *https = false; *port = 80;
    const char* p = url;
    if (!strncmp(p, "https://", 8)) { *https = true; *port = 443; p += 8; }
    else if (!strncmp(p, "http://", 7)) p += 7;
    else return false;
    const char* slash = strchr(p, '/');
    const char* colon = strchr(p, ':');
    size_t hlen;
    if (colon && (!slash || colon < slash)) { hlen = colon - p; *port = atoi(colon + 1); }
    else hlen = slash ? (size_t)(slash - p) : strlen(p);
    if (hlen == 0 || hlen >= hostSz) return false;
    memcpy(host, p, hlen); host[hlen] = 0;
    snprintf(path, pathSz, "%s", slash ? slash : "/");
    return true;
}

ssize_t rawRecv(HttpStream* hs, void* buf, size_t n) {
    if (hs->tls) {
        if (hs->tlsNonBlock) {
            u64 t0 = armGetSystemTick();
            for (;;) {
                if (!g_running) return -1;
                u32 got = 0;
                Result rc = sslConnectionRead(&hs->conn, buf, (u32)n, &got);
                if (R_FAILED(rc)) return -1;
                if (got > 0) return (ssize_t)got;
                u32 ev = 0;
                rc = sslConnectionPoll(&hs->conn, SslPollEvent_Read, &ev, 200);
                if (R_FAILED(rc)) return -1;
                if (armGetSystemTick() - t0 > 5ULL * 19'200'000ULL) return -1;
                svcSleepThread(10'000'000);
            }
        }
        u32 got = 0;
        Result rc = sslConnectionRead(&hs->conn, buf, (u32)n, &got);
        if (R_FAILED(rc)) return -1;
        return (ssize_t)got;
    }
    return recv(hs->sock, buf, n, 0);
}

ssize_t rawSend(HttpStream* hs, const void* buf, size_t n) {
    if (hs->tls) {
        u32 got = 0;
        Result rc = sslConnectionWrite(&hs->conn, buf, (u32)n, &got);
        if (R_FAILED(rc)) return -1;
        return (ssize_t)got;
    }
    return send(hs->sock, buf, n, 0);
}

bool readLine(HttpStream* hs, char* out, size_t cap) {
    size_t i = 0; char c;
    while (i + 1 < cap) {
        ssize_t r = rawRecv(hs, &c, 1);
        if (r <= 0) return false;
        if (c == '\n') break;
        if (c != '\r') out[i++] = c;
    }
    out[i] = 0; return true;
}

bool sendAll(HttpStream* hs, const void* data, size_t size) {
    const char* p = static_cast<const char*>(data);
    while (size > 0) {
        ssize_t sent = rawSend(hs, p, size);
        if (sent <= 0) return false;
        p += sent; size -= static_cast<size_t>(sent);
    }
    return true;
}

bool readExact(HttpStream* hs, void* data, size_t size) {
    char* p = static_cast<char*>(data);
    size_t done = 0;
    while (done < size) {
        ssize_t got = rawRecv(hs, p + done, size - done);
        if (got <= 0) return false;
        done += static_cast<size_t>(got);
    }
    return true;
}

bool readPayload(HttpStream* hs, void* buffer, size_t size, size_t* outRead) {
    size_t done = 0;
    u8* out = static_cast<u8*>(buffer);
    while (done < size && g_running) {
        if (hs->chunked) {
            if (hs->chunkRemain == 0) {
                if (!hs->chunkStart) { char crlf[2]; if (!readExact(hs, crlf, 2)) break; }
                char line[128];
                if (!readLine(hs, line, sizeof(line))) break;
                char* semi = strchr(line, ';'); if (semi) *semi = 0;
                char* tail = nullptr;
                unsigned long chunkSize = strtoul(line, &tail, 16);
                if (tail == line || chunkSize == 0 || chunkSize > 0x400000UL) {
                    while (readLine(hs, line, sizeof(line)) && line[0] != 0) {}
                    break;
                }
                hs->chunkRemain = static_cast<int>(chunkSize);
                hs->chunkStart = false;
            }
        }
        size_t want = size - done;
        if (hs->chunked && want > static_cast<size_t>(hs->chunkRemain)) want = static_cast<size_t>(hs->chunkRemain);
        ssize_t got = rawRecv(hs, out + done, want);
        if (got <= 0) break;
        done += static_cast<size_t>(got);
        if (hs->chunked) hs->chunkRemain -= static_cast<int>(got);
    }
    *outRead = done;
    return done == size;
}

void setStreamTitle(const char* metadata, size_t length) {
    if (!metadata || length == 0) return;
    char block[4096];
    size_t n = length < sizeof(block) - 1 ? length : sizeof(block) - 1;
    memcpy(block, metadata, n); block[n] = 0;
    const char* marker = strstr(block, "StreamTitle='");
    if (!marker) return;
    marker += 13;
    const char* end = strstr(marker, "';");
    size_t count = end ? static_cast<size_t>(end - marker) : strlen(marker);
    if (count > 127) count = 127;
    std::lock_guard<std::mutex> lk(g_mtx);
    memcpy(g_title, marker, count); g_title[count] = 0;
}

bool containsIgnoreCase(const char* text, const char* search) {
    if (!text || !search) return false;
    size_t len = strlen(search);
    for (; *text; ++text) if (strncasecmp(text, search, len) == 0) return true;
    return false;
}

bool tlsSetup(HttpStream* hs, int sock, const char* host) {
    if (R_FAILED(sslCreateContext(&hs->ctx, SslVersion_Auto))) { setErr("tls ctx"); return false; }
    if (R_FAILED(sslContextCreateConnection(&hs->ctx, &hs->conn))) {
        sslContextClose(&hs->ctx); setErr("tls conn"); return false;
    }
    sslConnectionSetOption(&hs->conn, SslOptionType_DoNotCloseSocket, true);
    errno = 0;
    (void)socketSslConnectionSetSocketDescriptor(&hs->conn, sock);
    if (errno != ENOENT) {
        sslConnectionClose(&hs->conn); sslContextClose(&hs->ctx); setErr("tls fd"); return false;
    }
    sslConnectionSetHostName(&hs->conn, host, (u32)strlen(host) + 1);
    sslConnectionSetIoMode(&hs->conn, SslIoMode_Blocking);
    Result torc = sslConnectionSetIoTimeout(&hs->conn, 5000);   // [16.0.0+]
    if (R_FAILED(torc)) {
        // FW<16: handshake в NonBlocking с poll-циклом, максимум 8 с
        sslConnectionSetIoMode(&hs->conn, SslIoMode_NonBlocking);
        u64 t0 = armGetSystemTick();
        for (;;) {
            if (!g_running) { sslConnectionClose(&hs->conn); sslContextClose(&hs->ctx); return false; }
            Result hr = sslConnectionDoHandshake(&hs->conn, nullptr, nullptr, nullptr, 0);
            if (R_SUCCEEDED(hr)) break;
            if (armGetSystemTick() - t0 > 8ULL * 19'200'000ULL) {
                sslConnectionClose(&hs->conn); sslContextClose(&hs->ctx); setErr("tls handshake timeout"); return false;
            }
            u32 ev = 0;
            sslConnectionPoll(&hs->conn, SslPollEvent_Read | SslPollEvent_Write, &ev, 100);
        }
        hs->tlsNonBlock = true;
    } else {
        if (R_FAILED(sslConnectionDoHandshake(&hs->conn, nullptr, nullptr, nullptr, 0))) {
            sslConnectionClose(&hs->conn); sslContextClose(&hs->ctx); setErr("tls handshake"); return false;
        }
    }
    hs->tls = true;
    return true;
}

bool httpOpen(const char* url, HttpStream* hs, s64 rangeStart) {
    char current[512];
    snprintf(current, sizeof(current), "%s", url ? url : "");

    for (int hop = 0; hop < 6 && g_running; hop++) {
        char host[128], path[256];
        int port = 80; bool https = false;
        if (!parseUrl(current, host, sizeof(host), &port, path, sizeof(path), &https)) { setErr("bad url"); return false; }

        char portString[8]; snprintf(portString, sizeof(portString), "%d", port);
        struct addrinfo hints{}; struct addrinfo* resolved = nullptr;
        hints.ai_family = AF_INET; hints.ai_socktype = SOCK_STREAM;
        if (getaddrinfo(host, portString, &hints, &resolved) != 0 || !resolved) { setErr("dns fail"); return false; }
        int sock = socket(resolved->ai_family, resolved->ai_socktype, resolved->ai_protocol);
        if (sock < 0) { freeaddrinfo(resolved); setErr("socket fail"); return false; }
        struct timeval timeout{5, 0};
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        int fl = fcntl(sock, F_GETFL, 0);
        fcntl(sock, F_SETFL, fl | O_NONBLOCK);
        int cr = connect(sock, resolved->ai_addr, resolved->ai_addrlen);
        freeaddrinfo(resolved);
        if (cr < 0) {
            struct pollfd pfd; pfd.fd = sock; pfd.events = POLLOUT; pfd.revents = 0;
            int pr = poll(&pfd, 1, 4000);
            int soerr = 0; socklen_t sl = sizeof(soerr);
            getsockopt(sock, SOL_SOCKET, SO_ERROR, &soerr, &sl);
            if (pr <= 0 || soerr != 0) { close(sock); setErr("connect fail"); return false; }
        }
        fcntl(sock, F_SETFL, fl);

        hs->sock = sock; hs->tls = false; hs->tlsNonBlock = false;
        hs->metaInt = 0; hs->untilMeta = 0; hs->chunked = false; hs->chunkRemain = 0; hs->chunkStart = true;

        if (https && !tlsSetup(hs, sock, host)) { close(sock); hs->sock = -1; return false; }

        char request[768];
        int rl;
        if (rangeStart > 0) {
            rl = snprintf(request, sizeof(request),
                "GET %s HTTP/1.1\r\nHost: %s\r\nUser-Agent: RadioNX/2.2 (Switch)\r\n"
                "Icy-MetaData: 1\r\nAccept: */*\r\nConnection: close\r\nRange: bytes=%lld-\r\n\r\n",
                path, host, (long long)rangeStart);
        } else {
            rl = snprintf(request, sizeof(request),
                "GET %s HTTP/1.1\r\nHost: %s\r\nUser-Agent: RadioNX/2.2 (Switch)\r\n"
                "Icy-MetaData: 1\r\nAccept: */*\r\nConnection: close\r\n\r\n", path, host);
        }
        if (rl <= 0 || (size_t)rl >= sizeof(request) || !sendAll(hs, request, (size_t)rl)) {
            httpClose(hs); setErr("send fail"); return false;
        }

        char line[512];
        if (!readLine(hs, line, sizeof(line))) { httpClose(hs); setErr("no response"); return false; }
        int code = 0;
        if (sscanf(line, "HTTP/%*s %d", &code) != 1) sscanf(line, "ICY %d", &code);

        char location[512] = {}; int metaInt = 0; bool chunked = false;
        while (readLine(hs, line, sizeof(line))) {
            if (line[0] == 0) break;
            if (!strncasecmp(line, "Location:", 9)) {
                const char* v = line + 9; while (*v == ' ' || *v == '\t') ++v;
                snprintf(location, sizeof(location), "%s", v);
            } else if (!strncasecmp(line, "icy-metaint:", 12)) metaInt = atoi(line + 12);
            else if (!strncasecmp(line, "Transfer-Encoding:", 18) && containsIgnoreCase(line, "chunked")) chunked = true;
        }

        if (code >= 300 && code < 400 && location[0]) {
            char redirected[512];
            if (!strncmp(location, "http://", 7) || !strncmp(location, "https://", 8))
                snprintf(redirected, sizeof(redirected), "%s", location);
            else if (location[0] == '/')
                snprintf(redirected, sizeof(redirected), "%s://%s:%d%s", https ? "https" : "http", host, port, location);
            else {
                char basePath[256]; snprintf(basePath, sizeof(basePath), "%s", path);
                char* ls = strrchr(basePath, '/'); if (ls) ls[1] = 0; else snprintf(basePath, sizeof(basePath), "/");
                snprintf(redirected, sizeof(redirected), "%s://%s:%d%s%s", https ? "https" : "http", host, port, basePath, location);
            }
            httpClose(hs);
            snprintf(current, sizeof(current), "%s", redirected);
            continue;
        }
        if (code != 200 && code != 206) { httpClose(hs); setErr(code ? "http error" : "bad status line"); return false; }

        hs->metaInt = metaInt > 0 ? metaInt : 0;
        hs->untilMeta = hs->metaInt;
        hs->chunked = chunked; hs->chunkRemain = 0; hs->chunkStart = true;
        return true;
    }
    setErr("too many redirects");
    return false;
}

void httpClose(HttpStream* hs) {
    if (hs->tls) {
        sslConnectionClose(&hs->conn);
        sslContextClose(&hs->ctx);
        hs->tls = false;
    }
    if (hs->sock >= 0) { close(hs->sock); hs->sock = -1; }
}

size_t httpRead(HttpStream* hs, void* buffer, size_t size) {
    size_t done = 0;
    u8* out = static_cast<u8*>(buffer);
    while (done < size && g_running) {
        if (hs->metaInt > 0 && hs->untilMeta == 0) {
            u8 blocks = 0; size_t got = 0;
            if (!readPayload(hs, &blocks, 1, &got) || got != 1) break;
            const size_t metadataBytes = (size_t)blocks * 16;
            if (metadataBytes > 0) {
                char metadata[4096]; size_t metaRead = 0;
                while (metaRead < metadataBytes) {
                    size_t part = 0;
                    readPayload(hs, metadata + metaRead, metadataBytes - metaRead, &part);
                    if (part == 0) break;
                    metaRead += part;
                }
                setStreamTitle(metadata, metaRead);
            }
            hs->untilMeta = hs->metaInt;
            continue;
        }
        size_t want = size - done;
        if (hs->metaInt > 0 && want > (size_t)hs->untilMeta) want = (size_t)hs->untilMeta;
        size_t got = 0;
        readPayload(hs, out + done, want, &got);
        if (got == 0) break;
        done += got;
        if (hs->metaInt > 0) hs->untilMeta -= (int)got;
    }
    return done;
}

size_t onRead(void* ud, void* buf, size_t n) { return httpRead((HttpStream*)ud, buf, n); }

} // anonymous

void Init() {
    mkdir("sdmc:/switch/RadioNX", 0777);
    mkdir("sdmc:/switch/RadioNX/data", 0777);
    g_running = true; g_paused = false; g_hasUrl = false; g_urlGen = 0;
    g_url[0] = 0; g_urlList[0] = 0; g_volume = 0.8f; g_state = RNX_STOPPED; g_srcRate = 48000;
    g_title[0] = 0; g_err[0] = 0;
    g_liveFlags = 0; g_seekSec = 0; g_durSec = 0; g_bps = 0; g_byteOff = 0;
    ringClear();
    std::lock_guard<std::mutex> lk(g_monMtx);
    memset(g_mon, 0, sizeof(g_mon)); g_monPos = 0; g_monFrame = 0;
}
void Shutdown() { g_running = false; }
bool ShouldRun() { return g_running; }
bool IsPaused() { std::lock_guard<std::mutex> lk(g_mtx); return g_paused; }
u32 State() { std::lock_guard<std::mutex> lk(g_mtx); return g_state; }
bool RingReady() {
    const bool ready = ringUsed() > 8192 * 2;
    if (ready) { std::lock_guard<std::mutex> lk(g_mtx); if (g_state == RNX_BUFFERING) g_state = RNX_PLAYING; }
    return ready;
}
size_t RingRead(u8* dst, size_t want) {
    std::lock_guard<std::mutex> lk(g_ringMtx);
    size_t k = want < g_used ? want : g_used;
    for (size_t i = 0; i < k; i++) { dst[i] = g_ring[g_tail]; g_tail = (g_tail + 1) % RING_BYTES; }
    g_used -= k; return k;
}

void Stop();

void SetUrlEx(const char* url, size_t len, const RnxStationParams* p) {
    if (!url || len == 0) { Stop(); return; }
    std::lock_guard<std::mutex> lk(g_mtx);
    if (len > 1023) len = 1023;
    memcpy(g_urlList, url, len); g_urlList[len] = 0;
    const char* nl = strchr(g_urlList, '\n');
    size_t pl = nl ? (size_t)(nl - g_urlList) : len;
    if (pl > 255) pl = 255;
    memcpy(g_url, g_urlList, pl); g_url[pl] = 0;
    g_hasUrl = true; g_paused = false; g_urlGen++;
    g_title[0] = 0; g_err[0] = 0; g_state = RNX_BUFFERING;
    g_liveFlags = p ? p->flags : 0;
    g_seekSec   = p ? p->seek_sec : 0;
    g_durSec    = p ? p->dur_sec : 0;
    g_bps       = p ? p->bytes_per_sec : 0;
    g_byteOff   = p ? p->byte_offset : 0;
    ringClear();
    { std::lock_guard<std::mutex> ml(g_monMtx); memset(g_mon, 0, sizeof(g_mon)); g_monPos = 0; g_monFrame = 0; }
}
void SetUrl(const char* url, size_t len) { SetUrlEx(url, len, nullptr); }

void Stop() {
    std::lock_guard<std::mutex> lk(g_mtx);
    g_hasUrl = false; g_urlGen++; g_state = RNX_STOPPED; g_title[0] = 0;
    g_liveFlags = 0; g_byteOff = 0; g_urlList[0] = 0;
    ringClear();
}
void Pause()  { std::lock_guard<std::mutex> lk(g_mtx); g_paused = true;  g_state = RNX_PAUSED; }
void Resume() {
    const bool buffered = ringUsed() != 0;
    std::lock_guard<std::mutex> lk(g_mtx);
    g_paused = false; g_state = buffered ? RNX_PLAYING : RNX_BUFFERING;
}
void SetVolume(float v) {
    if (v < 0) v = 0;
    if (v > 1) v = 1;
    std::lock_guard<std::mutex> lk(g_mtx); g_volume = v;
    audoutSetAudioOutVolume(v);
}
void GetStatus(RnxStatus* out) {
    std::lock_guard<std::mutex> lk(g_mtx);
    memset(out, 0, sizeof(*out));
    out->state = g_state; out->sample_rate = g_srcRate; out->volume = g_volume;
    out->buffer_ms = (u32)((ringUsed() * 1000ULL) / (48000ULL * 4ULL));
    snprintf(out->title, sizeof(out->title), "%s", g_title);
    snprintf(out->url, sizeof(out->url), "%s", g_url);
    snprintf(out->err, sizeof(out->err), "%s", g_err);
}
void GetSamples(s16* out, size_t n) {
    std::lock_guard<std::mutex> lk(g_monMtx);
    if (n > RNX_SAMPLES) n = RNX_SAMPLES;
    for (size_t i = 0; i < n; i++) out[i] = g_mon[(g_monPos + i) % RNX_SAMPLES];
}

void NetThread(void*) {
    static s16 inbuf[1152 * 2];
    static s16 outbuf[1152 * 8 * 2];
    static drmp3 mp3;
    u32 lastGen = 0xFFFFFFFFu;
    s64 byteOff = 0;
    u64 startTick = 0;
    int ci = 0;

    while (g_running) {
        char list[1024]; u32 gen; bool has, paused;
        u32 liveFlags; s64 seekSec, durSec, bps, initByte;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            gen = g_urlGen; has = g_hasUrl; paused = g_paused;
            memcpy(list, g_urlList, sizeof(list));
            liveFlags = g_liveFlags; seekSec = g_seekSec; durSec = g_durSec; bps = g_bps; initByte = g_byteOff;
        }
        if (!has) { svcSleepThread(50'000'000); continue; }
        if (paused) { svcSleepThread(40'000'000); continue; }
        if (gen != lastGen) { lastGen = gen; byteOff = initByte; startTick = armGetSystemTick(); ci = 0; }

        char urls[4][256]; int nurl = 0;
        {
            char* p = list;
            while (nurl < 4) {
                char* nl = strchr(p, '\n');
                if (nl) *nl = 0;
                if (*p) { snprintf(urls[nurl], 256, "%s", p); nurl++; }
                if (!nl) break;
                p = nl + 1;
            }
        }
        if (nurl == 0) { svcSleepThread(50'000'000); continue; }

        HttpStream hs;
        bool opened = false;
        for (int a = 0; a < nurl && g_running; a++) {
            int idx = (ci + a) % nurl;
            s64 off = (idx == 0) ? byteOff : 0;
            if (httpOpen(urls[idx], &hs, off)) { opened = true; ci = idx; break; }
            std::lock_guard<std::mutex> lk(g_mtx);
            if (g_urlGen != gen) break;
        }
        if (!opened) { ci = (ci + 1) % nurl; svcSleepThread(1'000'000'000); continue; }

        if (!drmp3_init(&mp3, onRead, nullptr, nullptr, nullptr, &hs, nullptr)) {
            httpClose(&hs); setErr("mp3 init fail"); ci = (ci + 1) % nurl; svcSleepThread(1'000'000'000); continue;
        }
        u32 srcRate = mp3.sampleRate; int srcCh = mp3.channels;
        Resamp rs; rs.init(srcRate);
        { std::lock_guard<std::mutex> lk(g_mtx); g_srcRate = srcRate; }
        logf("stream ok: %u Hz %d ch icy=%d tls=%d ci=%d off=%lld", srcRate, srcCh, hs.metaInt, (int)hs.tls, ci, (long long)byteOff);

        while (g_running) {
            {
                std::lock_guard<std::mutex> lk(g_mtx);
                if (g_urlGen != gen || !g_hasUrl) break;
                paused = g_paused;
            }
            if (paused) { svcSleepThread(40'000'000); continue; }
            u64 n = drmp3_read_pcm_frames_s16(&mp3, 1152, inbuf);
            if (n == 0) break;
            size_t of = rs.run(inbuf, (size_t)n, srcCh, outbuf, 1152 * 8);
            if (!ringWrite((const u8*)outbuf, of * 4, gen)) break;
            monitorWrite(outbuf, of);
            if (ringUsed() > RING_BYTES / 4) setState(RNX_PLAYING);
        }
        drmp3_uninit(&mp3);
        httpClose(&hs);

        bool wrap = false;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            if (g_running && g_urlGen == gen && g_hasUrl && !g_paused) {
                g_state = RNX_BUFFERING;
                if ((liveFlags & 1) && durSec > 0 && bps > 0) {
                    u64 elapsed = (armGetSystemTick() - startTick) / 19200000ULL;
                    s64 ns = (seekSec + (s64)elapsed) % durSec;
                    if (ns > durSec - 15) ns = 0;
                    byteOff = ns * bps;
                    wrap = true;
                }
            }
        }
        if (!wrap) svcSleepThread(300'000'000);
    }
}

} // namespace engine