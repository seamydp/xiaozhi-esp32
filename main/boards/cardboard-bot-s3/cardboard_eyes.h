#pragma once
// 小纸壳的「眼睛」（2026-12-13）
//
// 为什么自己画：小智 v2.5.3 的 Display::SetEmotion() 只是把 emoji 字形塞进左下角一个
// 32x32 的 label（见 display/oled_display.cc 的 SetEmotion），没有帧、没有动画；而且这块是
// 1bpp 单色 SSD1306，noto 的彩色 emoji 在上面只剩一坨实心块，根本看不出「害羞」。
//
// 两种画法，优先用表情包：
//   1) 表情包（face.bin，2026-12-13 加）：测试站「第 09 步 表情游乐场」画好的 128x64 单色帧，
//      打包进 assets 分区的 face.bin。这里用 lv_canvas(I1) 直接贴帧，跟着状态切换 + 眨眼 + 瞳孔跟手。
//      换表情只要重刷 assets 分区（0x800000），不用重编固件。
//   2) 程序化眼睛（下面这套，没装表情包时的兜底）：lv_obj 画两只胶囊眼 + lv_arc 月牙 + 腮红。
//      读不到 face.bin 就自动用它，所以表情包刷坏了也不会黑屏。
//
// 状态源：Application::GetDeviceState()（空闲才露脸）+ 触摸回调（摸头=害羞/可爱）+ 红外方向（追手）
//        + Display::SetEmotion()（服务端每句回复带的 emotion，21 个标准情绪名 → 表情包里的情绪脸）
//        ⚠️ 2026-12-13 23:40 起整屏情绪脸**默认关闭**：语音时上游屏左下角已有 noto emoji 小表情，
//        整屏再盖一张脸太突然。开关在 cardboard_oled_display.h 的 kFullscreenEmotion（现在是 false），
//        打开才会有人调用本文件的 SetEmotion()；那之后 idle 待机的左看右看/哈欠/打盹不受影响。
// 线程：lv_timer 回调跑在 esp_lvgl_port 的 LVGL 任务里，可以直接改 obj；触摸回调在 robot 任务里，
// 只写一个 volatile 标志，由 Tick() 消费 —— 跨任务绝不直接碰 LVGL（避免锁/崩溃）。
//
// ⚠️ 极性：面板走 0xA6（cardboard_bot_board.cc 里写死了，别再改 0xA7），而 esp_lvgl_port 的单色转换
//    把 LVGL 的「亮」写成显存位 0，0xA6 下是位 1 点亮 → **整个 LVGL 画面到屏上是反的**。
//    上游聊天界面正是靠这个反转把"浅底深字"呈现成"深底亮字"（小智的经典观感），所以极性不能动。
//    结论：本文件自己画的所有东西都**反着上色** —— 要发亮用 lv_color_black()，要变黑用 lv_color_white()。
//    （改颜色/改画布前先看这一条，2026-12-13 为此返工过两次。）

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <lvgl.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>

#include "application.h"
#include "assets.h"
#include "config.h"
#include "cardboard_mood.h"
#include "cardboard_game.h"

// 5x7 点阵字模（行主序：7 行，每行低 5 位 bit4..bit0 = 左到右 5 列）。
// ★ 这张表和测试站 face-lab 的状态页预览逐字节相同，改一边就要改另一边 —— 保证「预览=真机」。
// 索引：0-9 是 '0'-'9'，10-35 是 'A'-'Z'，36 空格，37 冒号。
static constexpr uint8_t kCbotFont[38][7] = {
    {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, // 0
    {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, // 1
    {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, // 2
    {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}, // 3
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, // 4
    {0x1F,0x10,0x10,0x1E,0x01,0x01,0x1E}, // 5
    {0x0E,0x10,0x10,0x1E,0x11,0x11,0x0E}, // 6
    {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, // 7
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, // 8
    {0x0E,0x11,0x11,0x0F,0x01,0x01,0x0E}, // 9
    {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}, // A
    {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, // B
    {0x0F,0x10,0x10,0x10,0x10,0x10,0x0F}, // C
    {0x1E,0x11,0x11,0x11,0x11,0x11,0x1E}, // D
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, // E
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}, // F
    {0x0F,0x10,0x10,0x17,0x11,0x11,0x0E}, // G
    {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, // H
    {0x1F,0x04,0x04,0x04,0x04,0x04,0x1F}, // I
    {0x07,0x01,0x01,0x01,0x01,0x11,0x0E}, // J
    {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, // K
    {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, // L
    {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}, // M
    {0x11,0x19,0x19,0x15,0x13,0x13,0x11}, // N
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, // O
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, // P
    {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}, // Q
    {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}, // R
    {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, // S
    {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}, // T
    {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}, // U
    {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}, // V
    {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}, // W
    {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, // X
    {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}, // Y
    {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}, // Z
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // 空格
    {0x00,0x04,0x04,0x00,0x04,0x04,0x00}, // :
};

// 12x12 汉字点阵（每行 12 位，bit11..bit0 = 左到右 12 列）。用黑体 21px 渲染到 24x24 再
// 2x2 多数决降采样生成。索引顺序：0内 1心 2状 3态 4精 5力 6情 7亲 8密 9离 10开 11分
// 12钟 13困 14了 15难 16过 17爱 18你 19一 20般。
// ★ 与测试站 mood-preview.js 的 HANZI 表逐字节相同，改一边就要改另一边 —— 保证预览=真机。
static constexpr uint16_t kCbotHanzi[21][12] = {
  {0x0040,0x03FC,0x07FC,0x0644,0x0664,0x0694,0x0704,0x0604,0x060C,0x0008,0x0000,0x0000},
  {0x0040,0x0060,0x0000,0x0288,0x0684,0x0686,0x0480,0x0088,0x00F8,0x0000,0x0000,0x0000},
  {0x0130,0x0514,0x0510,0x01FE,0x0130,0x0330,0x0528,0x0168,0x0144,0x0080,0x0000,0x0000},
  {0x0040,0x07FC,0x00A0,0x0090,0x034C,0x0404,0x0228,0x0784,0x04F8,0x0000,0x0000,0x0000},
  {0x0310,0x07FC,0x0738,0x077C,0x0378,0x03FC,0x077C,0x037C,0x0344,0x0008,0x0000,0x0000},
  {0x0040,0x0040,0x03FC,0x0044,0x0044,0x00C4,0x0084,0x0184,0x031C,0x0010,0x0000,0x0000},
  {0x027C,0x027C,0x077C,0x06FE,0x0678,0x027C,0x027C,0x027C,0x024C,0x0040,0x0000,0x0000},
  {0x0040,0x03FC,0x0090,0x07FC,0x0060,0x03FC,0x0060,0x0368,0x0664,0x0040,0x0000,0x0000},
  {0x0040,0x07FC,0x0050,0x02B4,0x02CC,0x07F0,0x0260,0x036C,0x03FC,0x0000,0x0000,0x0000},
  {0x0040,0x03FC,0x02E0,0x0294,0x03FC,0x03FC,0x07FC,0x07F4,0x068C,0x0004,0x0000,0x0000},
  {0x03FC,0x0090,0x0090,0x0090,0x07FE,0x0090,0x0090,0x0110,0x0210,0x0010,0x0000,0x0000},
  {0x00A0,0x0190,0x0118,0x020C,0x05F8,0x0088,0x0098,0x0198,0x0330,0x0000,0x0000,0x0000},
  {0x0210,0x0310,0x077C,0x0754,0x0354,0x07FC,0x0354,0x0390,0x0310,0x0010,0x0000,0x0000},
  {0x03FC,0x0604,0x0644,0x07F4,0x06C4,0x06D4,0x0744,0x0604,0x07FC,0x0004,0x0000,0x0000},
  {0x03F8,0x03F8,0x0030,0x0060,0x0040,0x0040,0x0040,0x0040,0x00C0,0x0080,0x0000,0x0000},
  {0x0010,0x07C0,0x017C,0x05D8,0x03FC,0x0358,0x037C,0x06D8,0x047E,0x0000,0x0000,0x0000},
  {0x0008,0x0208,0x00FC,0x0608,0x0748,0x0348,0x0308,0x0338,0x07FC,0x007C,0x0000,0x0000},
  {0x03FC,0x03C8,0x0148,0x07FC,0x03FC,0x0080,0x01F8,0x0250,0x04FC,0x010C,0x0000,0x0000},
  {0x0160,0x037C,0x027C,0x06B4,0x0230,0x0278,0x02B4,0x02B0,0x0230,0x0020,0x0000,0x0000},
  {0x0000,0x0000,0x0000,0x0000,0x07FE,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000},
  {0x0118,0x03A8,0x02A8,0x03A6,0x07BC,0x02A4,0x0798,0x0498,0x04AC,0x0040,0x0000,0x0000},
};

class CardboardEyes {
public:
    // 必须在 OledDisplay 构造之后调用（那时 lvgl_port_init 已完成、lv_layer_top() 可用）
    void Attach() {
        if (layer_ != nullptr) {
            return;
        }
        layer_ = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(layer_);
        lv_obj_set_size(layer_, DISPLAY_WIDTH, DISPLAY_HEIGHT);
        lv_obj_set_pos(layer_, 0, 0);
        lv_obj_set_style_bg_color(layer_, lv_color_white(), 0);
        // ↑ 这块屏是「反着画」的：esp_lvgl_port 的单色转换把 LVGL 的亮写成显存位 0、暗写成位 1，
        //   而 0xA6 下面板是位 1 点亮 → LVGL 白色在屏上是暗的、黑色才是亮的。
        //   上游聊天界面（浅底深字）正好靠这个反转呈现出深底亮字，所以这里也跟着反着来：
        //   这一层的"背景"用白色（屏上=不亮），要发光的东西一律用黑色（屏上=亮）。
        lv_obj_set_style_bg_opa(layer_, LV_OPA_COVER, 0);   // 盖住下层的「待机」文字
        lv_obj_remove_flag(layer_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(layer_, LV_OBJ_FLAG_HIDDEN);        // 先藏着，空闲了再露

        for (int i = 0; i < 2; i++) {
            // 睁眼：圆角胶囊，单色屏上就是一个饱满的竖椭圆（照小纸壳的脸）
            eye_[i] = lv_obj_create(layer_);
            lv_obj_remove_style_all(eye_[i]);
            lv_obj_set_style_bg_color(eye_[i], lv_color_black(), 0);   // 反着画：黑色上屏才是亮
            lv_obj_set_style_bg_opa(eye_[i], LV_OPA_COVER, 0);
            lv_obj_set_style_radius(eye_[i], LV_RADIUS_CIRCLE, 0);
            lv_obj_set_size(eye_[i], kEyeW, kEyeH);
            lv_obj_set_pos(eye_[i], kEyeCx[i] - kEyeW / 2, kEyeCy - kEyeH / 2);

            // 害羞眼：上半圆弧（月牙 ^），lv_arc 只画 bg 段，indicator 置空
            arc_[i] = lv_arc_create(layer_);
            lv_obj_remove_style_all(arc_[i]);
            lv_obj_remove_flag(arc_[i], LV_OBJ_FLAG_CLICKABLE);
            lv_obj_set_size(arc_[i], kArcSize, kArcSize);
            lv_obj_set_pos(arc_[i], kEyeCx[i] - kArcSize / 2, kEyeCy - kArcSize / 2 - 2);
            lv_arc_set_bg_angles(arc_[i], 180, 360);   // LVGL 里 270° 朝上，180→360 正好是顶部拱形
            lv_arc_set_angles(arc_[i], 0, 0);          // 不画进度弧
            lv_obj_set_style_arc_width(arc_[i], 6, LV_PART_MAIN);
            lv_obj_set_style_arc_color(arc_[i], lv_color_black(), LV_PART_MAIN);   // 反着画
            lv_obj_set_style_arc_opa(arc_[i], LV_OPA_COVER, LV_PART_MAIN);
            lv_obj_set_style_arc_rounded(arc_[i], true, LV_PART_MAIN);
            lv_obj_set_style_bg_opa(arc_[i], LV_OPA_TRANSP, LV_PART_MAIN);
            lv_obj_add_flag(arc_[i], LV_OBJ_FLAG_HIDDEN);

            // 腮红：眼睛下外侧的小胶囊，单色屏上只能是白色斑块，但位置一摆就懂
            blush_[i] = lv_obj_create(layer_);
            lv_obj_remove_style_all(blush_[i]);
            lv_obj_set_style_bg_color(blush_[i], lv_color_black(), 0);   // 反着画
            lv_obj_set_style_bg_opa(blush_[i], LV_OPA_COVER, 0);
            lv_obj_set_style_radius(blush_[i], LV_RADIUS_CIRCLE, 0);
            lv_obj_set_size(blush_[i], kBlushW, kBlushH);
            lv_obj_set_pos(blush_[i], kBlushX[i], kBlushY);
            lv_obj_add_flag(blush_[i], LV_OBJ_FLAG_HIDDEN);
        }

        timer_ = lv_timer_create([](lv_timer_t* t) {
            static_cast<CardboardEyes*>(lv_timer_get_user_data(t))->Tick();
        }, kTickMs, this);
        ESP_LOGI(TAG, "眼睛层已建立（%dx%d），空闲时显示", DISPLAY_WIDTH, DISPLAY_HEIGHT);
    }

    // 任意任务都能调：只写标志，真正的 LVGL 操作在 Tick() 里做
    void OnPet() { shy_req_ = true; }

    // 内心状态页：摸头时弹出来显示 energy/mood/bond 约 3 秒。
    // 跨任务安全：只写 volatile 时间戳，LVGL 操作在 Tick() 里做。
    // 任何交互（说话/害羞/情绪/红外追手）都会提前结束它，不挡正常互动。
    void ShowStatus(uint32_t ms = 3000) { status_ms_ = ms; status_req_ = true; }

    // 连摸 5 下彩蛋：做一张"被挠痒痒"的开心笑脸，约 2.6 秒。
    // 跨任务安全：只写 volatile 标志，LVGL 操作在 Tick() 里做。
    void OnTickle() { tickle_req_ = true; }

    // 上游 Display::SetEmotion() 转进来的情绪名（服务端 llm 消息的 emotion 字段、休眠、告警都走这里）。
    // ⚠️ 现在默认没有任何调用者（见文件顶部：整屏情绪脸关闭，语音时用上游左下角小表情）。
    // 打开 cardboard_oled_display.h 的 kFullscreenEmotion 就会重新接上，逻辑不用改。
    // 命中下面 kEmotionFaces 的 21 个标准情绪名才会被当成"表情"，其余（warning/cancel/robot_2/
    // cloud_download 这些图标名）直接忽略 —— 否则弹个告警也会让脸变成哭脸。
    // 跨任务安全：只写 volatile 序号，LVGL 操作留给 Tick()，和 OnPet() 同一套做法。
    void SetEmotion(const char* emotion) {
        if (emotion == nullptr) {
            return;
        }
        // neutral 是上游的"默认脸"（空闲/连接中/聆听/关闭告警都会发），不是情绪反应：
        // 放行它会让每次开始聆听都拿 idle 脸盖 2.2 秒字幕，所以这里直接忽略。
        if (std::strcmp(emotion, "neutral") == 0) {
            return;
        }
        for (int i = 0; i < static_cast<int>(sizeof(kEmotionFaces) / sizeof(kEmotionFaces[0])); i++) {
            if (std::strcmp(kEmotionFaces[i].emotion, emotion) == 0) {
                emotion_id_ = i + 1;
                // C++26 里对 volatile 做 ++ 已弃用（-Werror），写成读-改-写
                emotion_seq_ = static_cast<uint32_t>(emotion_seq_) + 1;
                return;
            }
        }
    }

    // 红外方向：-1 手在左、+1 手在右、0 没有。只在有表情包时用来让瞳孔跟手。
    void SetGazeSource(std::function<int()> source) { gaze_ = std::move(source); }

    // 打盹开始时回调（板子里播犯困咕噜声）。在 LVGL 任务里调用。
    void SetSleepCallback(std::function<void()> cb) { sleep_callback_ = std::move(cb); }

private:
    static constexpr const char* TAG = "CardboardEyes";
    // 128x64 上的坐标：眼睛中心 (44,30) 和 (84,30)，宽 26 高 30
    static constexpr int kEyeCx[2] = {44, 84};
    static constexpr int kEyeCy = 30;
    static constexpr int kEyeW = 26, kEyeH = 30, kBlinkH = 6;
    static constexpr int kArcSize = 32;
    static constexpr int kBlushX[2] = {10, 98};
    static constexpr int kBlushY = 48;
    static constexpr int kBlushW = 20, kBlushH = 6;
    static constexpr uint32_t kTickMs = 60;
    static constexpr uint32_t kBlinkCloseMs = 70;
    static constexpr uint32_t kShyMs = 2200;
    static constexpr uint32_t kTickleMs = 2600;  // 连摸彩蛋笑脸停留
    static constexpr uint32_t kEmotionMs = 2200;   // 情绪脸停留多久（服务端每句话都会发 emotion，够看到）
    static constexpr uint32_t kBlinkMinGapMs = 2200, kBlinkMaxExtraMs = 3800;

    // ---- 待机自发行为（2026-12-13 晚 / 12-14 加循环）----
    // 用户要的是"待机时它有自己的一套表情动作，别死板"，所以做成一个**环**：
    //   平静 1.5s → 每 1.7–4.2s 换一个动作：看左 / 看右 / 抬头 / 回正
    //   待机满 9s 以后，14% 的概率来一次"无聊"（半拉眼皮 + 撇嘴）2 秒
    //   待机满 30s → 打哈欠 0.9s → 闭眼打盹 25s → 睁眼 0.33s（wake 三帧）→
    //   回到"左看看右看看"，再过 30s 又困 —— 循环，人一走就能看它自己活着
    //   任何交互（摸头 / 手靠近 / 开始听或说 / 情绪脸）都立刻打断，回到现实
    static constexpr uint32_t kIdleLookMinMs = 1700, kIdleLookExtraMs = 2500;
    static constexpr uint32_t kIdleFirstLookMs = 1500;      // 刚进待机先正眼看一会儿
    static constexpr uint32_t kDrowsyAfterMs = 30000;       // 多久没人理开始犯困
    static constexpr uint32_t kYawnMs = 900;                // 打哈欠那张脸停多久
    static constexpr uint32_t kDozeMs = 25000;              // 打盹多久自己醒
    static constexpr uint32_t kWakeFallbackMs = 420;        // 表情包里没有 wake 时，睁眼用多久
    static constexpr uint32_t kBoredAfterMs = 9000;         // 待机满多久才会"无聊"
    static constexpr uint32_t kBoredMs = 2000;              // 无聊脸停多久
    // 持续内心驱动（2026-12-18）：犯困/无聊的"性格"随 NVS 里的状态变，不是固定值。
    static constexpr uint32_t kDrowsyLowMs = 12000;         // 精力低：12 秒就犯困
    static constexpr uint32_t kDrowsyHighMs = 45000;        // 精力足：45 秒才犯困
    static constexpr uint32_t kSadMs = 2400;                // 委屈脸停多久
    static constexpr uint32_t kLoveMs = 1800;              // 喜欢脸停多久
    static constexpr uint32_t kLookUpMs = 1700;             // 抬头看一眼
    static constexpr int kGazePx = 3;                       // 眼睛整体横移几像素（±1 格视线）
    static constexpr int kDrowsyEyeH = 13;                  // 困了：眼睛压到 30 的 45%，半闭状态

    // ---- 表情包（face.bin）----
    // 格式（全部小端）：
    //   'F','A','C','1' | u8 version=1 | u8 count | u16 保留
    //   每个状态：char name[8] | u8 frames | u8 保留[3]
    //             每帧：u16 时长ms | u8 位图[1024]（128x64 1bpp，行优先，高位在左）
    static constexpr int kFaceFrameBytes = 128 * 64 / 8;
    static constexpr int kFaceFrame = 2 + kFaceFrameBytes;   // 时长 + 位图
    static constexpr int kFaceMaxStates = 32;   // 5 个基础状态 + 20 个情绪脸（neutral 复用 idle）
    // 整屏 128x64 都能画，不做裁剪。
    // 这块是双色屏：y>=48 的像素点亮相只能是琥珀（黄），那是发光材料决定的，软件改不了。
    // 所以不在这限制画到哪 —— 表情游乐场的预览会按真屏上色（y>=48 显示成琥珀），
    // 页面看到什么，屏上就是什么（哪怕是一张黄嘴）。
    struct FaceEntry {
        char name[8];
        uint8_t frames;
        const uint8_t* data;   // 指向第一帧（时长在 data[0..1]）
    };

    // 官方 21 个情绪名 → face.bin 里的状态名。
    // ⚠️ face.bin 的状态名只有 8 字节（7 字符 + 结尾 0），所以长名字用短名；
    //    这张表必须和测试站第 09 步 face-lab.js 的 EMOTIONS 完全一致，改一边就要改另一边。
    struct EmotionFace {
        const char* emotion;   // 服务端 / Display::SetEmotion() 用的原名
        const char* face;      // 表情包里的状态名
    };
    static constexpr EmotionFace kEmotionFaces[] = {
        {"neutral", "idle"},     {"happy", "happy"},   {"laughing", "laugh"},
        {"funny", "funny"},      {"sad", "sad"},       {"angry", "angry"},
        {"crying", "cry"},       {"loving", "love"},   {"embarrassed", "shy"},
        {"surprised", "surpr"},  {"shocked", "shock"}, {"thinking", "think"},
        {"winking", "wink"},     {"cool", "cool"},     {"relaxed", "relax"},
        {"delicious", "yummy"},  {"kissy", "kiss"},    {"confident", "proud"},
        {"sleepy", "sleep"},     {"silly", "silly"},   {"confused", "confuse"},
    };
    static constexpr int kEmotionCount =
        static_cast<int>(sizeof(kEmotionFaces) / sizeof(kEmotionFaces[0]));

    lv_obj_t* layer_ = nullptr;
    lv_obj_t* eye_[2] = {nullptr, nullptr};
    lv_obj_t* arc_[2] = {nullptr, nullptr};
    lv_obj_t* blush_[2] = {nullptr, nullptr};
    lv_timer_t* timer_ = nullptr;

    volatile bool shy_req_ = false;
    bool shown_ = false, shy_drawn_ = false, blinking_ = false;
    uint32_t shy_until_ = 0, blink_start_ = 0, next_blink_at_ = 0;

    // 内心状态页（跨任务：req/ms volatile 由 robot 任务写；until/drawn 只在 LVGL 任务读写）
    volatile bool status_req_ = false;
    volatile uint32_t status_ms_ = 3000;
    uint32_t status_until_ = 0;
    bool status_drawn_ = false;

    // 待机自发行为（只在 LVGL 任务里读写）
    int idle_gaze_ = 0;            // 自己选的视线：-1 左 / 0 中 / +1 右
    uint32_t idle_next_at_ = 0;    // 下一次换动作
    uint32_t idle_since_ = 0;      // 连续待机起点（0 = 不在待机）
    bool dozing_ = false;          // 正在打盹（闭眼）
    uint32_t yawn_until_ = 0;      // 打盹开头那一下哈欠
    uint32_t doze_until_ = 0;      // 打盹结束（自己醒）
    uint32_t wake_until_ = 0;      // 睁眼动画播到什么时候
    uint32_t bored_until_ = 0;     // 无聊脸停到什么时候
    uint32_t look_up_until_ = 0;   // 抬头看一眼到什么时候
    uint32_t sad_until_ = 0;       // 低心情时的委屈脸（NVS 状态驱动）
    uint32_t love_until_ = 0;     // 高亲密度偶尔冒出来的喜欢脸
    volatile bool tickle_req_ = false;   // 连摸彩蛋（跨任务写标志）
    uint32_t tickle_until_ = 0;          // 被挠痒痒笑脸窗口
    std::function<void()> sleep_callback_;  // 打盹回调（播犯困声）

    // 情绪（SetEmotion 跨任务写：序号 + 名字 id；时间戳只在 LVGL 任务里算，避免跨任务时间戳下溢）
    volatile int emotion_id_ = 0;
    volatile uint32_t emotion_seq_ = 0;
    uint32_t emotion_seen_ = 0, emotion_until_ = 0;

    std::function<int()> gaze_;

    // 表情包运行时
    lv_obj_t* canvas_ = nullptr;
    // 128x64 ARGB8888 = 32KB（优先 PSRAM）。真彩画布，避免 I1 位掩码语义与 palette 布局两个坑。
    static constexpr size_t kFaceArgbBytes = (size_t)DISPLAY_WIDTH * DISPLAY_HEIGHT * 4;
    lv_color32_t* face_argb_ = nullptr;
    FaceEntry face_states_[kFaceMaxStates] = {};
    int face_count_ = 0;
    bool face_loaded_ = false, face_tried_ = false;
    uint32_t face_next_try_ = 0;
    const FaceEntry* face_cur_ = nullptr;
    int face_frame_ = 0;
    uint32_t face_at_ = 0;

    static uint32_t Now() { return esp_timer_get_time() / 1000; }
    static bool Reached(uint32_t now, uint32_t at) { return static_cast<int32_t>(now - at) >= 0; }
    // 犯困等待时间随"精力"变：energy 0→12s，70→约 35s，100→45s（线性）。
    static uint32_t DrowsyDelay() {
        const int e = CardboardMood::GetInstance().energy();
        return kDrowsyLowMs + (kDrowsyHighMs - kDrowsyLowMs) * static_cast<uint32_t>(e) / 100;
    }
    // 时间窗语义：until 为 0 表示"这个动作没在播"（否则 0 会被当成早已过期，反而总是成立）
    static bool InWindow(uint32_t now, uint32_t until) {
        return until != 0 && static_cast<int32_t>(now - until) < 0;
    }

    // ---------- 表情包 ----------

    bool LoadFace() {
        void* ptr = nullptr;
        size_t size = 0;
        if (!Assets::GetInstance().GetAssetData("face.bin", ptr, size)) {
            return false;
        }
        const uint8_t* p = static_cast<const uint8_t*>(ptr);
        if (size < 8 || std::memcmp(p, "FAC1", 4) != 0 || p[4] != 1) {
            ESP_LOGW(TAG, "face.bin 格式不认识（magic/version），忽略");
            return false;
        }
        const int count = p[5];
        size_t off = 8;
        face_count_ = 0;
        for (int i = 0; i < count && face_count_ < kFaceMaxStates; i++) {
            if (off + 12 > size) {
                break;
            }
            FaceEntry entry = {};
            std::memcpy(entry.name, p + off, 8);
            entry.name[7] = '\0';                 // 最多 7 个字符，编辑器保证有结尾 0
            entry.frames = p[off + 8];
            off += 12;
            const size_t need = static_cast<size_t>(entry.frames) * kFaceFrame;
            if (entry.frames == 0 || off + need > size) {
                ESP_LOGW(TAG, "face.bin 里 %s 的帧数据越界，停在 %d 个状态", entry.name, face_count_);
                break;
            }
            entry.data = p + off;
            off += need;
            face_states_[face_count_++] = entry;
        }
        if (face_count_ == 0) {
            return false;
        }
        ESP_LOGI(TAG, "表情包已加载：%d 个状态（%u 字节）", face_count_, (unsigned)size);

        // ★ 画布必须是真彩 ARGB8888，不能用 I1 索引色（2026-12-13 实测两次踩坑）：
        //   ① 索引色的 draw_buf 把 palette 存在 data 最前面 8 字节，用外部静态数组当缓冲
        //      会把 palette 写进位图开头，渲染时又把位图开头当 palette；
        //   ② 更要命的是 I1 图源在 LVGL 里按「位掩码」理解 —— bit=1 用 palette 颜色画、
        //      bit=0 当透明，于是"黑底白眼睛"变成"整屏只有亮色"，黄蓝双色屏上就是
        //      上蓝下黄一片亮，看不到任何形状。
        //   ARGB8888 是普通真彩，alpha=255 实心覆盖，渲染到 I1 屏是最常规的路径。
        face_argb_ = static_cast<lv_color32_t*>(
            heap_caps_malloc(kFaceArgbBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (face_argb_ == nullptr) {
            face_argb_ = static_cast<lv_color32_t*>(heap_caps_malloc(kFaceArgbBytes, MALLOC_CAP_8BIT));
        }
        if (face_argb_ == nullptr) {
            ESP_LOGW(TAG, "画布缓冲 %u 字节分配失败，回到程序化眼睛", (unsigned)kFaceArgbBytes);
            return false;
        }
        canvas_ = lv_canvas_create(layer_);
        lv_obj_remove_style_all(canvas_);   // 去掉主题自带的白色圆角底
        lv_canvas_set_buffer(canvas_, face_argb_, DISPLAY_WIDTH, DISPLAY_HEIGHT, LV_COLOR_FORMAT_ARGB8888);
        lv_obj_set_pos(canvas_, 0, 0);
        lv_obj_remove_flag(canvas_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(canvas_, LV_OBJ_FLAG_CLICKABLE);
        ESP_LOGI(TAG, "表情画画布 ARGB8888 %dx%d（%u 字节）buffer=%p",
                 DISPLAY_WIDTH, DISPLAY_HEIGHT, (unsigned)kFaceArgbBytes, (void*)face_argb_);
        for (int i = 0; i < 2; i++) {   // 表情包接管画面：程序化眼睛全部藏起来
            lv_obj_add_flag(eye_[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(arc_[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(blush_[i], LV_OBJ_FLAG_HIDDEN);
        }
        for (int i = 0; i < face_count_; i++) {
            ESP_LOGI(TAG, "  状态 %s：%d 帧", face_states_[i].name, face_states_[i].frames);
        }
        return true;
    }

    const FaceEntry* FindFace(const char* name) const {
        for (int i = 0; i < face_count_; i++) {
            if (std::strcmp(face_states_[i].name, name) == 0) {
                return &face_states_[i];
            }
        }
        return nullptr;
    }

    static uint16_t FrameMs(const FaceEntry* e, int frame) {
        const uint8_t* f = e->data + static_cast<size_t>(frame) * kFaceFrame;
        return static_cast<uint16_t>(f[0] | (f[1] << 8));
    }

    uint32_t FaceTotalMs(const FaceEntry* e) const {
        uint32_t total = 0;
        for (int i = 0; i < e->frames; i++) {
            total += FrameMs(e, i);
        }
        return total == 0 ? 500 : total;
    }

    void FaceShowFrame(const FaceEntry* e, int frame) {
        if (canvas_ == nullptr || face_argb_ == nullptr || e == nullptr || frame < 0 || frame >= e->frames) {
            return;
        }
        const uint8_t* f = e->data + static_cast<size_t>(frame) * kFaceFrame + 2;
        // ⚠️ 颜色是反的（见文件顶部/Attach 的说明）：位图里"亮"的像素要填 LVGL 黑色，
        //    "暗"的像素填 LVGL 白色 —— 屏上才会回到"黑底白眼睛"。
        const lv_color32_t lit = lv_color32_make(0, 0, 0, 255);       // 先 r,g,b,a；屏上 = 亮
        const lv_color32_t dark = lv_color32_make(255, 255, 255, 255); // 屏上 = 暗（黑底）
        const int row_bytes = DISPLAY_WIDTH / 8;
        lv_color32_t* dst = face_argb_;
        // 整 64 行照贴（不做区域裁剪）：y>=48 在真屏上是琥珀色，和游乐场预览一致
        for (int y = 0; y < DISPLAY_HEIGHT; y++) {
            const uint8_t* row = f + y * row_bytes;
            lv_color32_t* out = dst + y * DISPLAY_WIDTH;
            for (int x = 0; x < DISPLAY_WIDTH; x++) {
                const bool on = (row[x >> 3] & (0x80 >> (x & 7))) != 0;
                out[x] = on ? lit : dark;
            }
        }
        lv_obj_invalidate(canvas_);
    }

    // ---------- 内心状态页（2026-12-18）----------
    // 直接画进同一块 ARGB8888 画布，复用表情的「反色」规则：lit=黑(屏上亮)、dark=白(屏上暗)。
    // 用手工 5x7 点阵，不依赖 LVGL 字体 —— 且和测试站 face-lab 用同一份字模，预览=真机。
    void StatusPixel(int x, int y, bool lit) {
        face_argb_[y * DISPLAY_WIDTH + x] =
            lit ? lv_color32_make(0, 0, 0, 255) : lv_color32_make(255, 255, 255, 255);
    }

    static const uint8_t* FontRows(char c) {
        if (c >= '0' && c <= '9') return kCbotFont[c - '0'];
        if (c >= 'A' && c <= 'Z') return kCbotFont[10 + (c - 'A')];
        if (c == ' ') return kCbotFont[36];
        if (c == ':') return kCbotFont[37];
        return kCbotFont[36];
    }

    // 画一个 5x7 字符，scale 倍放大。返回下一个字符的 x。
    int StatusChar(int x, int y, char c, int scale, bool lit) {
        const uint8_t* rows = FontRows(c);
        for (int r = 0; r < 7; r++) {
            for (int col = 0; col < 5; col++) {
                if ((rows[r] & (0x10 >> col)) == 0) continue;   // 每行低 5 位，bit4(0x10) 是最左列
                for (int sy = 0; sy < scale; sy++) {
                    for (int sx = 0; sx < scale; sx++) {
                        const int px = x + col * scale + sx;
                        const int py = y + r * scale + sy;
                        if (px >= 0 && px < DISPLAY_WIDTH && py >= 0 && py < DISPLAY_HEIGHT) {
                            StatusPixel(px, py, lit);
                        }
                    }
                }
            }
        }
        return x + 6 * scale;   // 字宽 5 + 列间距 1
    }

    int StatusText(int x, int y, const char* s, int scale, bool lit) {
        int cx = x;
        for (const char* p = s; *p != '\0'; p++) {
            cx = StatusChar(cx, y, *p, scale, lit);
        }
        return cx;
    }

    // 画一个 12x12 汉字（字模索引见 kCbotHanzi）。返回下一个字的 x（字宽 12 + 间距 1）。
    int StatusHanzi(int x, int y, int idx, bool lit) {
        if (idx < 0 || idx >= 21) return x + 13;
        const uint16_t* rows = kCbotHanzi[idx];
        for (int r = 0; r < 12; r++) {
            for (int col = 0; col < 12; col++) {
                if ((rows[r] & (0x0800 >> col)) == 0) continue;   // bit11(0x800)=最左列
                const int px = x + col, py = y + r;
                if (px >= 0 && px < DISPLAY_WIDTH && py >= 0 && py < DISPLAY_HEIGHT) {
                    StatusPixel(px, py, lit);
                }
            }
        }
        return x + 13;
    }

    // 画实心矩形（坐标左上 + 宽高，越界裁剪）
    void StatusRect(int x, int y, int w, int h, bool lit) {
        for (int yy = y; yy < y + h; yy++) {
            for (int xx = x; xx < x + w; xx++) {
                if (xx >= 0 && xx < DISPLAY_WIDTH && yy >= 0 && yy < DISPLAY_HEIGHT) {
                    StatusPixel(xx, yy, lit);
                }
            }
        }
    }

    // 清屏为暗（白），再画状态页。布局与测试站 face-lab 的状态页预览完全一致。
    void DrawStatusPage() {
        if (face_argb_ == nullptr || canvas_ == nullptr) {
            return;   // 没有画布（表情包还没加载）就不画，等下一轮
        }
        // 底色：全暗 = lv_color_white = 屏上不亮
        for (int i = 0; i < DISPLAY_WIDTH * DISPLAY_HEIGHT; i++) {
            face_argb_[i] = lv_color32_make(255, 255, 255, 255);
        }

        const CardboardMood& m = CardboardMood::GetInstance();

        // 三条：精力 / 心情 / 亲密（汉字 12x12，全部落在 y<48 的蓝白区）
        // 标签 {4,5}=精力 {1,6}=心情 {7,8}=亲密
        const int labels[3][2] = {{4, 5}, {1, 6}, {7, 8}};
        const int vals[3] = {m.energy(), m.mood(), m.bond()};
        const int bar_x = 30, bar_w = 72, bar_h = 9;
        for (int i = 0; i < 3; i++) {
            const int y = 4 + i * 15;   // 4 / 19 / 34，行高 12 + 间隔 3，末行到 46
            int cx = StatusHanzi(2, y, labels[i][0], true);
            StatusHanzi(cx, y, labels[i][1], true);
            // 槽（暗底）+ 填充（val% 对应宽度）
            StatusRect(bar_x, y + 2, bar_w, bar_h, false);
            StatusRect(bar_x, y + 2, bar_w * vals[i] / 100, bar_h, true);
            // 数值右对齐到屏边（数字仍是国际通用的阿拉伯数字）
            char num[5];
            std::snprintf(num, sizeof(num), "%d", vals[i]);
            const int num_w = static_cast<int>(std::strlen(num)) * 6;
            StatusText(DISPLAY_WIDTH - 2 - num_w, y + 3, num, 1, true);
        }

        // 底部琥珀区（y>=48）：左=心情词（两字），右=离开 N 分
        // {13,14}=困了 {15,16}=难过 {17,18}=爱你 {10,1}=开心 {19,20}=一般
        const int* word;
        const int wSleep[2] = {13, 14}, wSad[2] = {15, 16}, wLove[2] = {17, 18},
                  wHappy[2] = {10, 1}, wOk[2] = {19, 20};
        if (m.energy() < 25) word = wSleep;
        else if (m.mood() < 35) word = wSad;
        else if (m.bond() > 70) word = wLove;
        else if (m.energy() > 75 && m.mood() > 65) word = wHappy;
        else word = wOk;
        StatusHanzi(2, 49, word[0], true);
        StatusHanzi(15, 49, word[1], true);

        char away[8];
        std::snprintf(away, sizeof(away), "%u", static_cast<unsigned>(m.away_seconds() / 60));
        int ax = StatusHanzi(74, 49, 9, true);    // 离
        ax = StatusHanzi(ax, 49, 10, true);       // 开
        ax = StatusText(ax + 1, 52, away, 1, true);
        StatusHanzi(ax + 1, 49, 11, true);        // 分

        lv_obj_invalidate(canvas_);
    }

    // 追光点游戏画面（2026-12-18）：每帧重画——清屏、画一个会跑的实心球、顶部写分数。
    // 球位置由 robot 任务写进 CbotGame()（atomic），这里只读；绘制走和状态页同一套反色规则。
    void DrawGame() {
        if (face_argb_ == nullptr || canvas_ == nullptr) return;
        // 清屏为暗（白 = 灭）
        for (int i = 0; i < DISPLAY_WIDTH * DISPLAY_HEIGHT; i++) {
            face_argb_[i] = lv_color32_make(255, 255, 255, 255);
        }
        const auto& g = CbotGame();
        // 顶部：分数（用 5x7 字模，scale=1）
        char sc[16];
        std::snprintf(sc, sizeof(sc), "SCORE %d", g.score.load());
        StatusText(3, 2, sc, 1, true);
        // 分隔线
        StatusRect(2, 12, DISPLAY_WIDTH - 4, 1, true);
        // 小球：半径 5 的实心圆（勾边用暗，让球更立体）
        const int bx = std::max(6, std::min(DISPLAY_WIDTH - 7, g.ball_x.load()));
        const int by = std::max(18, std::min(DISPLAY_HEIGHT - 7, g.ball_y.load()));
        for (int dy = -5; dy <= 5; dy++) {
            for (int dx = -5; dx <= 5; dx++) {
                if (dx * dx + dy * dy <= 25) {
                    StatusPixel(bx + dx, by + dy, true);
                }
            }
        }
        // 球心留一个亮点（暗色小点），像高光
        StatusPixel(bx - 1, by - 1, false);
        StatusPixel(bx, by - 1, false);
        lv_obj_invalidate(canvas_);
    }

    const char* EmotionFaceName() const {
        const int id = emotion_id_;
        if (id <= 0 || id > kEmotionCount) {
            return nullptr;
        }
        return kEmotionFaces[id - 1].face;
    }

    const char* EmotionName() const {
        const int id = emotion_id_;
        if (id <= 0 || id > kEmotionCount) {
            return "-";
        }
        return kEmotionFaces[id - 1].emotion;
    }

    uint32_t WakeFaceMs() const {
        const FaceEntry* w = FindFace("wake");
        return w != nullptr ? FaceTotalMs(w) : kWakeFallbackMs;
    }

    // 当前该显示哪张脸。优先级从"必须马上响应"到"待机小动作"：
    //   摸头 > 情绪 > 打盹(哈欠→闭眼) > 刚醒睁眼 > 无聊 > 抬头 > 眨眼 > 视线
    const char* DesiredFace(uint32_t now, bool shy, bool emo) const {
        if (InWindow(now, tickle_until_)) {
            return "laugh";              // 连摸彩蛋：被挠痒痒的开心笑脸
        }
        if (shy) {
            return "pet";
        }
        if (emo) {
            // 表情包里画了这张情绪脸才切；没画就自然回落到 idle（下面 FindFace 会兜）
            const char* f = EmotionFaceName();
            if (f != nullptr) {
                return f;
            }
        }
        if (dozing_) {
            // 打盹开头先张一次嘴（哈欠），然后闭眼 —— 比"啪一下闭眼"自然
            return InWindow(now, yawn_until_) ? "yawn" : "sleep";
        }
        if (InWindow(now, wake_until_)) {
            return "wake";                 // 眼睛一帧一帧睁开
        }
        if (InWindow(now, love_until_)) {
            return "love";                 // 亲密度高时偶尔冒出来的喜欢脸
        }
        if (InWindow(now, sad_until_)) {
            return "sad";                  // 心情低时的委屈脸
        }
        if (InWindow(now, bored_until_)) {
            return "bored";                // 半拉眼皮：无聊
        }
        if (InWindow(now, look_up_until_)) {
            return "look_u";               // 抬头看一眼
        }
        if (blinking_) {
            return "blink";
        }
        // 视线：红外有人手优先跟着手，没人就自己左看右看
        int g = 0;
        if (gaze_) {
            g = gaze_();
        }
        if (g == 0) {
            g = idle_gaze_;
        }
        if (g < 0) {
            return "idle_l";
        }
        if (g > 0) {
            return "idle_r";
        }
        return "idle";
    }

    void FaceTick(uint32_t now, bool shy, bool emo) {
        const char* want = DesiredFace(now, shy, emo);
        const FaceEntry* e = FindFace(want);
        if (e == nullptr) {
            e = FindFace("idle");
        }
        if (e == nullptr) {
            return;
        }
        if (face_cur_ != e) {
            face_cur_ = e;
            face_frame_ = 0;
            face_at_ = now;
            FaceShowFrame(e, 0);
            return;
        }
        const uint16_t ms = FrameMs(e, face_frame_);
        if (now - face_at_ >= (ms == 0 ? 200 : ms)) {
            face_frame_ = (face_frame_ + 1) % e->frames;
            face_at_ = now;
            FaceShowFrame(e, face_frame_);
        }
    }

    // ---------- 程序化眼睛（兜底）----------

    void SetShy(bool on) {
        if (shy_drawn_ == on) {
            return;
        }
        shy_drawn_ = on;
        for (int i = 0; i < 2; i++) {
            if (on) {
                lv_obj_add_flag(eye_[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(arc_[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(blush_[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_remove_flag(eye_[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(arc_[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(blush_[i], LV_OBJ_FLAG_HIDDEN);
                SetEyeGeom(0, kEyeH);
            }
        }
    }

    // 眨眼/困倦/看左看右都只改这三个数：眼睛中心不动，只压高度；整张脸横移 dx。
    // 弓形眼和腮红跟着一起移，否则"视线偏了但腮红没动"看着像贴图错位。
    void SetEyeGeom(int dx, int h) {
        const int y = kEyeCy - h / 2;
        for (int i = 0; i < 2; i++) {
            lv_obj_set_size(eye_[i], kEyeW, h);
            lv_obj_set_pos(eye_[i], kEyeCx[i] - kEyeW / 2 + dx, y);
            lv_obj_set_pos(arc_[i], kEyeCx[i] - kArcSize / 2 + dx, kEyeCy - kArcSize / 2 - 2);
            lv_obj_set_pos(blush_[i], kBlushX[i] + dx, kBlushY);
        }
    }

    void Tick() {
        if (layer_ == nullptr) {
            return;
        }
        const uint32_t now = Now();
        const bool idle = Application::GetInstance().GetDeviceState() == kDeviceStateIdle;

        // 表情包是懒加载的：assets 分区在 Application::Initialize() 里才 Apply，
        // 板子构造时还读不到。所以这里开机后一直重试约 20 秒，读不到就用程序化眼睛。
        if (!face_loaded_ && !face_tried_ && Reached(now, face_next_try_)) {
            face_loaded_ = LoadFace();
            if (face_loaded_) {
                face_tried_ = true;
                ESP_LOGI(TAG, "改用表情包画面（face.bin）");
            } else if (now > 20000) {
                face_tried_ = true;
                ESP_LOGI(TAG, "没有可用表情包，用程序化眼睛");
            } else {
                face_next_try_ = now + 1000;
            }
        }

        if (shy_req_) {
            shy_req_ = false;
            shy_until_ = now + kShyMs;
            ESP_LOGI(TAG, "害羞 2.2 秒（摸头）");
        }
        const bool shy = shy_until_ != 0 && !Reached(now, shy_until_);
        if (!shy) {
            shy_until_ = 0;
        }

        // ---- 连摸 5 下彩蛋：被挠痒痒的笑脸（优先级高于状态页）----
        if (tickle_req_) {
            tickle_req_ = false;
            tickle_until_ = now + kTickleMs;
            status_until_ = 0;   // 彩蛋盖掉摸头弹出的状态页
            status_req_ = false;
            status_drawn_ = false;
            ESP_LOGI(TAG, "连摸彩蛋：开心笑脸 %.1f 秒", kTickleMs / 1000.0f);
        }

        // ---- 内心状态页：摸头触发，最高显示优先级，任何交互提前结束 ----
        if (status_req_) {
            status_req_ = false;                       // 消费请求
            status_until_ = now + status_ms_;
            status_drawn_ = false;
            ESP_LOGI(TAG, "状态页弹出 %u ms（energy=%d mood=%d bond=%d）",
                     static_cast<unsigned>(status_ms_),
                     CardboardMood::GetInstance().energy(),
                     CardboardMood::GetInstance().mood(),
                     CardboardMood::GetInstance().bond());
        }
        bool status_on = InWindow(now, status_until_);
        if (status_on) {
            // 交互打断：说话/聆听、情绪脸、红外追手、害羞，都让位给现实
            const int hand = gaze_ ? gaze_() : 0;
            const bool emo_pending = emotion_seq_ != emotion_seen_;
            if (!idle || emo_pending || hand != 0) {
                status_until_ = 0;
                status_on = false;
                ESP_LOGI(TAG, "状态页被打断（有交互）");
            }
        }
        if (!status_on && status_drawn_) {
            status_drawn_ = false;
            // 状态页结束，强制让脸回到当前该显示的状态（清掉 face_cur_ 让下一帧重画）
            face_cur_ = nullptr;
        }

        // 情绪：序号变了就切一张脸 kEmotionMs（时间戳在这里算，别在 SetEmotion 里算）
        if (emotion_seq_ != emotion_seen_) {
            emotion_seen_ = emotion_seq_;
            emotion_until_ = now + kEmotionMs;
            ESP_LOGI(TAG, "情绪 %s → 脸 %s（%u ms）", EmotionName(),
                     EmotionFaceName() != nullptr ? EmotionFaceName() : "无，回落 idle",
                     static_cast<unsigned>(kEmotionMs));
        }
        const bool emo = emotion_until_ != 0 && !Reached(now, emotion_until_);
        if (!emo) {
            emotion_until_ = 0;
        }

        // ---- 待机自发行为：一个会自己转的环（看左看右 → 无聊 → 哈欠 → 打盹 → 醒）----
        // quiet = 真·没人理（空闲、没在害羞、没有情绪脸、没在玩游戏）才自己玩；一有交互就重置
        // 追光点游戏是明确互动：游戏期间不东张西望、不犯困打盹、不响咕噜声，退出后重新计时。
        const bool quiet = idle && !shy && !emo && !CbotGame().active.load();
        if (!quiet) {
            if (dozing_) {
                ESP_LOGI(TAG, "醒了（有交互）");
            }
            dozing_ = false;
            yawn_until_ = doze_until_ = wake_until_ = 0;
            bored_until_ = look_up_until_ = 0;
            sad_until_ = love_until_ = 0;
            idle_since_ = 0;
            idle_gaze_ = 0;
            idle_next_at_ = now + 800;
        } else {
            if (idle_since_ == 0) {
                idle_since_ = now;          // 刚开始待机：先正眼看 1.5 秒
                idle_next_at_ = now + kIdleFirstLookMs;
            }
            const int hand = gaze_ ? gaze_() : 0;
            if (dozing_) {
                // 打盹中：有手靠近就马上醒（比"等 25 秒"更像活物），否则到点自己醒
                if (hand != 0 || Reached(now, doze_until_)) {
                    dozing_ = false;
                    yawn_until_ = 0;
                    wake_until_ = now + WakeFaceMs() + 60;   // 播"睁眼"三帧
                    idle_since_ = now;                       // 重新计 30 秒
                    idle_next_at_ = now + 900;
                    // 注意 ESP_LOG 的 format 必须是字面量（宏里会拼字符串），所以用 %s 传
                    ESP_LOGI(TAG, "%s（接着东张西望）",
                             hand != 0 ? "手靠近，醒了" : "睡够了，自己醒");
                }
            } else if (hand != 0) {
                idle_gaze_ = hand;          // 手在附近：先跟着手（追手），手走了再自己看
                idle_next_at_ = now + 1500;
                idle_since_ = now;          // 有反应就算"有人理"，不会刚摸完就打盹
            } else if (Reached(now, idle_since_ + DrowsyDelay()) && !InWindow(now, wake_until_)) {
                dozing_ = true;
                yawn_until_ = now + kYawnMs;
                doze_until_ = now + kYawnMs + kDozeMs;
                idle_gaze_ = 0;             // 困了就不东张西望了
                bored_until_ = look_up_until_ = 0;
                sad_until_ = love_until_ = 0;
                ESP_LOGI(TAG, "待机 %u 秒没人理，犯困：哈欠 %.1fs → 打盹 %u 秒",
                         static_cast<unsigned>((now - idle_since_) / 1000),
                         kYawnMs / 1000.0f, static_cast<unsigned>(kDozeMs / 1000));
                if (sleep_callback_) sleep_callback_();   // 犯困咕噜声
            } else if (Reached(now, idle_next_at_)) {
                // 每 1.7–4.2 秒换一个动作，比例大致 看左 34% / 看右 34% / 抬头 12% /
                // 回正 6% / 无聊 14%（待机满 9 秒才出现）—— 一眼看不出规律
                const uint32_t since = now - idle_since_;
                const uint32_t r = esp_random() % 100;
                bored_until_ = 0;
                look_up_until_ = 0;
                sad_until_ = 0;
                love_until_ = 0;
                // 持续内心：mood 低 → 无聊的一部分变成委屈脸；bond 高 → 偶尔冒喜欢脸。
                const int mood = CardboardMood::GetInstance().mood();
                const int bond = CardboardMood::GetInstance().bond();
                const int boredPct = 14;              // 原本 14% 无聊
                const int sadPct = mood < 40 ? (40 - mood) / 2 : 0;   // 心情越低委屈脸越多（最多 20%）
                const int lovePct = bond > 60 ? (bond - 60) / 4 : 0;  // 越亲密越容易冒喜欢脸（最多 10%）
                if (since >= kBoredAfterMs && r < static_cast<uint32_t>(sadPct)) {
                    sad_until_ = now + kSadMs;
                    idle_gaze_ = 0;
                } else if (since >= kBoredAfterMs && r < static_cast<uint32_t>(sadPct + boredPct)) {
                    bored_until_ = now + kBoredMs;
                    idle_gaze_ = 0;
                } else if (since >= kBoredAfterMs && r < static_cast<uint32_t>(sadPct + boredPct + lovePct)) {
                    love_until_ = now + kLoveMs;
                    idle_gaze_ = 0;
                } else if (r < 26) {
                    look_up_until_ = now + kLookUpMs;
                    idle_gaze_ = 0;
                } else if (r < 60) {
                    idle_gaze_ = -1;
                } else if (r < 94) {
                    idle_gaze_ = 1;
                } else {
                    idle_gaze_ = 0;
                }
                // 无聊/抬头正在演的时候别被下一次动作打断（它俩比换视线长）
                uint32_t next = now + kIdleLookMinMs + esp_random() % kIdleLookExtraMs;
                if (bored_until_ != 0 && static_cast<int32_t>(next - bored_until_) < 0) {
                    next = bored_until_ + 400;
                }
                if (look_up_until_ != 0 && static_cast<int32_t>(next - look_up_until_) < 0) {
                    next = look_up_until_ + 300;
                }
                if (sad_until_ != 0 && static_cast<int32_t>(next - sad_until_) < 0) {
                    next = sad_until_ + 300;
                }
                if (love_until_ != 0 && static_cast<int32_t>(next - love_until_) < 0) {
                    next = love_until_ + 300;
                }
                idle_next_at_ = next;
            }
        }

        // 害羞优先：即使正在说话/聆听也把脸露出来 2 秒，反馈更直接
        // 情绪同理，但只在「空闲」或「表情包里真有这张脸」时才抢字幕，不然说话时白白挡字幕
        const char* emo_face = EmotionFaceName();
        const bool emo_has_face = face_loaded_ && emo_face != nullptr && FindFace(emo_face) != nullptr;
        const bool game_on = CbotGame().active.load();
        const bool want = idle || shy || status_on || game_on || (emo && (idle || emo_has_face));
        if (want != shown_) {
            shown_ = want;
            if (shown_) {
                lv_obj_remove_flag(layer_, LV_OBJ_FLAG_HIDDEN);
                next_blink_at_ = now + 1500;
                ESP_LOGI(TAG, "显示眼睛（%s%s）",
                         game_on ? "追光点游戏" : (status_on ? "状态页" : (shy ? "害羞" : (emo ? EmotionName() : "空闲"))),
                         face_loaded_ ? "，表情包" : "");
            } else {
                lv_obj_add_flag(layer_, LV_OBJ_FLAG_HIDDEN);
                blinking_ = false;
                face_cur_ = nullptr;
                ESP_LOGI(TAG, "隐藏眼睛（设备状态≠空闲）");
            }
        }
        if (!shown_) {
            return;
        }

        // 追光点游戏：每帧重画小球（动态），优先级最高
        if (game_on) {
            DrawGame();
            return;
        }

        // 状态页期间：画状态页（只画一次，静态内容），不眨眼不走表情动画
        if (status_on) {
            if (!status_drawn_) {
                DrawStatusPage();
                status_drawn_ = true;
            }
            return;
        }

        // 眨眼时长：表情包用打包时给的帧总时长，程序化眼睛用 kBlinkCloseMs
        uint32_t blink_ms = kBlinkCloseMs;
        bool can_blink = true;
        // 打盹 / 哈欠 / 睁眼 / 无聊 / 抬头这些"正在演的小动作"期间不插眨眼，
        // 否则眨眼会把那张脸闪掉（眨眼优先级比它们低，闪了也是白闪）
        if (dozing_ || InWindow(now, wake_until_) || InWindow(now, bored_until_) ||
            InWindow(now, look_up_until_)) {
            can_blink = false;
        }
        if (face_loaded_) {
            const FaceEntry* blink = FindFace("blink");
            if (blink != nullptr) {
                blink_ms = FaceTotalMs(blink);
            } else {
                can_blink = false;      // 这版表情包没做眨眼帧：就不闪，别卡住动画
            }
        }

        // 情绪脸在显示时先不眨眼（眨眼会把情绪脸闪掉一半）
        if (can_blink && !blinking_ && !shy && !emo && Reached(now, next_blink_at_)) {
            blinking_ = true;
            blink_start_ = now;
        }
        if (blinking_ && now - blink_start_ >= blink_ms) {
            blinking_ = false;
            // 10% 概率来一次"双眨"（隔 180ms 再眨一下），像真人不经意的连眨。
            if (esp_random() % 100 < 10) {
                next_blink_at_ = now + 180;
            } else {
                next_blink_at_ = now + kBlinkMinGapMs + esp_random() % kBlinkMaxExtraMs;
            }
        }

        if (face_loaded_) {
            FaceTick(now, shy, emo);
            return;
        }

        // ---- 程序化眼睛 ----
        SetShy(shy);
        if (shy) {
            blinking_ = false;
            return;
        }
        // 视线：有人手跟着手，没人就自己左看右看（整张脸横移 3px，单色屏上已经很明显）
        int g = gaze_ ? gaze_() : 0;
        if (g == 0) {
            g = idle_gaze_;
        }
        // 兜底这套没有表情包里的多种脸，就靠"眼睛压扁"表达：打盹半闭、眨眼闭、其余正常
        int height = blinking_ ? kBlinkH : kEyeH;
        if (dozing_) {
            height = kDrowsyEyeH;
        } else if (InWindow(now, bored_until_)) {
            height = kDrowsyEyeH + 2;      // 无聊：也半拉眼皮
        }
        SetEyeGeom(g * kGazePx, height);
    }
};
