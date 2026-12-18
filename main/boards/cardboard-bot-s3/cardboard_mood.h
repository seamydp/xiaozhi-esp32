#pragma once
// 小纸壳的「持续内心」（2026-12-18）
//
// 让它从"会反应的语音盒"变成"活物"的关键：有跨对话连续的状态。
// 三个 0-100 的数，存在 NVS（命名空间 cbot_mood，和舵机校准的 cbot 分开，互不干扰）：
//   energy 精力：随时间衰减，聊天也耗；低了更容易犯困、动作变慢
//   mood   心情：摸头/互动上升，久冷落回落；低了更容易露无聊/委屈脸
//   bond   亲密度：累计互动，缓慢衰减；高了更爱看你、更多开心/喜欢脸
// 另外记 last_seen_ms（开机后毫秒）算"离开多久"，喂给 LLM 让它能说"你终于来了"。
//
// 线程：所有写都在 robot 任务（Tick/OnPet/OnTalk/OnInteract 由它调），
//       读（eyes 的 LVGL 任务、board 的 MCP 回调）用 atomic 快照，跨任务不加锁、不撕裂。
//       NVS 每 kSaveIntervalMs 才写一次，不在高频路径上。

#include <esp_log.h>
#include <esp_timer.h>
#include <nvs.h>

#include <atomic>
#include <cstdint>

class CardboardMood {
public:
    static constexpr const char* TAG = "CardboardMood";

    static CardboardMood& GetInstance() {
        static CardboardMood instance;
        return instance;
    }

    // 改为 0-100 的快照读（跨任务安全）。
    int energy() const { return energy_.load(std::memory_order_relaxed); }
    int mood() const { return mood_.load(std::memory_order_relaxed); }
    int bond() const { return bond_.load(std::memory_order_relaxed); }
    uint32_t away_seconds() const {
        const uint32_t seen = last_seen_ms_.load(std::memory_order_relaxed);
        if (seen == 0) return 0;
        return (Now() - seen) / 1000;
    }

    void Initialize() {
        if (inited_) return;
        inited_ = true;
        nvs_handle_t nvs;
        if (nvs_open(kNs, NVS_READWRITE, &nvs) != ESP_OK) {
            ESP_LOGW(TAG, "NVS 打不开，状态只在本次开机有效");
            TouchSeen();
            return;
        }
        uint8_t e = 70, m = 60, b = 20;
        nvs_get_u8(nvs, "energy", &e);
        nvs_get_u8(nvs, "mood", &m);
        nvs_get_u8(nvs, "bond", &b);
        nvs_close(nvs);
        energy_.store(Clamp(e), std::memory_order_relaxed);
        mood_.store(Clamp(m), std::memory_order_relaxed);
        bond_.store(Clamp(b), std::memory_order_relaxed);
        TouchSeen();
        ESP_LOGI(TAG, "已加载 energy=%d mood=%d bond=%d", energy(), mood(), bond());
    }

    // robot 任务里每轮调用，内部自己节流：每 kTickIntervalMs 衰减一次，每 kSaveIntervalMs 写一次 NVS。
    void Tick() {
        if (!inited_) return;
        const uint32_t now = Now();
        if (last_tick_ == 0) { last_tick_ = now; return; }
        if (now - last_tick_ >= kTickIntervalMs) {
            const uint32_t steps = (now - last_tick_) / kTickIntervalMs;
            last_tick_ += steps * kTickIntervalMs;
            // 每分钟：醒着 energy-2、bond-0.5；mood 向 50 缓慢回归（离群就往中间拉 1）
            Decay(energy_, static_cast<int>(steps) * 2);
            Decay(bond_, static_cast<int>(steps));
            int mv = mood_.load(std::memory_order_relaxed);
            for (uint32_t i = 0; i < steps; i++) {
                if (mv > 50) mv -= 1;
                else if (mv < 50) mv += 1;
            }
            mood_.store(Clamp(mv), std::memory_order_relaxed);
            dirty_ = true;
        }
        if (dirty_ && now - last_save_ >= kSaveIntervalMs) {
            Save();
        }
    }

    void OnPet() {
        Bump(energy_, 2);
        Bump(mood_, 5);
        Bump(bond_, 3);
        TouchSeen();
        ESP_LOGI(TAG, "摸头 → energy=%d mood=%d bond=%d", energy(), mood(), bond());
    }

    void OnTalk() {
        Bump(mood_, 2);
        Decay(energy_, 1);   // 聊天耗神
        TouchSeen();
    }

    void OnInteract() { TouchSeen(); }   // 红外追手等"有人理"的迹象，只刷新计时

    void Save() {
        nvs_handle_t nvs;
        if (nvs_open(kNs, NVS_READWRITE, &nvs) != ESP_OK) return;
        nvs_set_u8(nvs, "energy", static_cast<uint8_t>(energy()));
        nvs_set_u8(nvs, "mood", static_cast<uint8_t>(mood()));
        nvs_set_u8(nvs, "bond", static_cast<uint8_t>(bond()));
        nvs_commit(nvs);
        nvs_close(nvs);
        dirty_ = false;
        last_save_ = Now();
        ESP_LOGI(TAG, "已保存 energy=%d mood=%d bond=%d", energy(), mood(), bond());
    }

    static constexpr uint32_t kTickIntervalMs = 60000;    // 衰减步长：1 分钟
    static constexpr uint32_t kSaveIntervalMs = 300000;   // NVS 写回：5 分钟

private:
    CardboardMood() {}

    static uint32_t Now() { return esp_timer_get_time() / 1000; }
    static int Clamp(int v) { return v < 0 ? 0 : (v > 100 ? 100 : v); }

    void TouchSeen() {
        last_seen_ms_.store(Now(), std::memory_order_relaxed);
        dirty_ = true;
    }

    static void Bump(std::atomic<int>& v, int d) {
        v.store(Clamp(v.load(std::memory_order_relaxed) + d), std::memory_order_relaxed);
    }
    static void Decay(std::atomic<int>& v, int d) {
        v.store(Clamp(v.load(std::memory_order_relaxed) - d), std::memory_order_relaxed);
    }

    static constexpr const char* kNs = "cbot_mood";
    std::atomic<int> energy_{70}, mood_{60}, bond_{20};
    std::atomic<uint32_t> last_seen_ms_{0};
    uint32_t last_tick_ = 0, last_save_ = 0;
    bool inited_ = false, dirty_ = false;
};
