#pragma once
// 追光点游戏的跨任务共享状态（2026-12-18）
// - robot 任务：算球的位置、让头跟随、判定"摸头抓到"、维护分数
// - LVGL 任务（eyes）：读球位置画到屏幕
// 全部用 atomic，跨任务无锁读写、不撕裂。header-only 单例（函数内 static，全程序唯一）。
#include <atomic>
#include <cstdint>

struct CardboardGameShared {
    std::atomic<bool> active{false};   // 游戏是否进行中
    std::atomic<int> ball_x{64};       // 球中心 x（0..127）
    std::atomic<int> ball_y{32};       // 球中心 y（0..63）
    std::atomic<int> score{0};         // 本局抓到次数
    std::atomic<int> best{0};          // 历史最高（开机从 NVS 读）
};

inline CardboardGameShared& CbotGame() {
    static CardboardGameShared s;
    return s;
}
