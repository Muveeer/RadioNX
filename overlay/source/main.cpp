#define TESLA_INIT_IMPL
#include <tesla.hpp>
#include "rnx_client.h"

#include <cstdio>
#include <cstring>
#include <algorithm>
#include <mutex>
#include <atomic>

// ---- общее между потоком меню и рабочим потоком IPC ----
static std::mutex g_mtx;
static RnxStatus g_status{};
static u64 g_lastOkTick  = 0;
static u64 g_lastCmdTick = 0;
static int   g_cmd    = 0;      // 0 нет, 1 resume, 2 pause, 3 stop
static float g_cmdVol = -1.0f;  // >=0 -> задать громкость

static std::atomic<bool> g_run{false};
static Thread g_worker;
static alignas(0x1000) u8 g_workerStack[0x4000];

static bool g_ok = false;
static char g_msg[96] = {};

static const char* stateText(u32 s) {
    switch (s) {
        case RNX_PLAYING:   return "Playing";
        case RNX_PAUSED:    return "Paused";
        case RNX_BUFFERING: return "Buffering";
        case RNX_FAILED:    return "Error";
        default:            return "Stopped";
    }
}

static void postCmd(int cmd) {
    std::lock_guard<std::mutex> lk(g_mtx);
    g_cmd = cmd;
    g_lastCmdTick = armGetSystemTick();
}

// ВСЕ вызовы rnx* — только здесь, никогда в потоке отрисовки.
static void workerMain(void*) {
    u32 tick = 0;
    while (g_run.load()) {
        int cmd; float vol;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            cmd = g_cmd;      g_cmd = 0;
            vol = g_cmdVol;   g_cmdVol = -1.0f;
        }
        if      (cmd == 1) rnxResume();
        else if (cmd == 2) rnxPause();
        else if (cmd == 3) rnxStop();
        if (vol >= 0.0f) rnxSetVolume(vol);

        if (++tick >= 5) {   // ~250 мс
            tick = 0;
            RnxStatus st{};
            if (R_SUCCEEDED(rnxGetStatus(&st))) {
                std::lock_guard<std::mutex> lk(g_mtx);
                g_status = st;
                g_lastOkTick = armGetSystemTick();
            }
        }
        svcSleepThread(50'000'000);
    }
}

class MainGui final : public tsl::Gui {
    tsl::elm::ListItem       *m_state = nullptr;
    tsl::elm::ListItem       *m_title = nullptr;
    tsl::elm::ToggleListItem *m_play  = nullptr;
    tsl::elm::TrackBar       *m_vol   = nullptr;
    u16 m_tick = 0;
public:
    tsl::elm::Element* createUI() override {
        auto frame = new tsl::elm::OverlayFrame("RadioNX", "background radio");
        auto list  = new tsl::elm::List();

        list->addItem(new tsl::elm::CategoryHeader("Now playing"));
        m_state = new tsl::elm::ListItem("State", "...");
        list->addItem(m_state);
        m_title = new tsl::elm::ListItem("Title", "...");
        list->addItem(m_title);

        list->addItem(new tsl::elm::CategoryHeader("Controls"));
        m_play = new tsl::elm::ToggleListItem("Playing", false);
        m_play->setStateChangedListener([](bool on){ postCmd(on ? 1 : 2); });
        list->addItem(m_play);

        m_vol = new tsl::elm::TrackBar("\uE13C");
        m_vol->setProgress(50);
        m_vol->setValueChangedListener([](u8 v){
            std::lock_guard<std::mutex> lk(g_mtx);
            g_cmdVol = v / 100.0f;
            g_lastCmdTick = armGetSystemTick();
        });
        list->addItem(m_vol);

        auto stop = new tsl::elm::ListItem("Stop");
        stop->setClickListener([](u64 keys){
            if (keys & HidNpadButton_A) { postCmd(3); return true; }
            return false;
        });
        list->addItem(stop);

        frame->setContent(list);
        return frame;
    }

    void update() override {
        if (++m_tick < 15) return;   // обновляем из кэша, IPC тут нет
        m_tick = 0;

        RnxStatus st; u64 lastOk, lastCmd;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            st = g_status; lastOk = g_lastOkTick; lastCmd = g_lastCmdTick;
        }
        u64 now = armGetSystemTick();
        bool stale     = (now - lastOk)  > 2ULL * 19'200'000ULL;  // >2 с
        bool recentCmd = (now - lastCmd) < 1ULL * 19'200'000ULL;  // <1 с

        m_state->setValue(stale ? "Not responding" : stateText(st.state));
        m_title->setValue(st.title[0] ? st.title : "-");
        if (!recentCmd) {
            m_play->setState(st.state == RNX_PLAYING);
            m_vol->setProgress(static_cast<u8>(std::clamp(st.volume, 0.0f, 1.0f) * 100.0f));
        }
    }
};

class ErrorGui final : public tsl::Gui {
    std::string m_msg;
public:
    explicit ErrorGui(const char* msg) : m_msg(msg) {}
    tsl::elm::Element* createUI() override {
        auto frame = new tsl::elm::OverlayFrame("RadioNX", "service");
        auto list  = new tsl::elm::List();
        list->addItem(new tsl::elm::CategoryHeader("Background service"));
        list->addItem(new tsl::elm::ListItem(m_msg));
        list->addItem(new tsl::elm::ListItem("Install sysmodule, then reboot"));
        frame->setContent(list);
        return frame;
    }
};

class RadioOverlay final : public tsl::Overlay {
public:
    void initServices() override {
        g_ok = false;
        Result rc = rnxInitialize();
        if (R_FAILED(rc)) {
            rnxLaunchService();
            for (int i = 0; i < 10 && R_FAILED(rc); i++) {
                svcSleepThread(200'000'000ULL);
                rc = rnxInitialize();
            }
        }
        if (R