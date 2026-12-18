#pragma once
// 上游 Display::SetEmotion() 的板型子类（2026-12-13）
//
// 上游 application.cc 会调用
//   display->SetEmotion("neutral")            （空闲 / 连接中 / 聆听）
//   display->SetEmotion(服务端 llm 的 emotion) （每句回复都会发）
// 而 OledDisplay::SetEmotion() 会把它变成屏**左下角 32x32 那一格里的小表情**：
//   ① noto_emoji_get_utf8(name) 把名字换成 emoji 的 UTF-8（如 happy → 🙂），
//   ② 用 font_noto_emoji_30_1（30px 单色 emoji 字体，编译进固件）渲染到 emotion_label_。
//   这两个字形的"预制"来自 managed_components/78__xiaozhi-fonts（noto_emoji.h/.c + 字体），
//   所以语音对话时左下角的表情**本来就是跟着大模型返回的 emotion 变的**，不用我们做任何事。
//
// ★ 2026-12-13 23:40 用户要求：**关掉我们加的整屏表情**。
//   因为语音时上游已经有左下角小表情了，而我们的表情包会把整块屏幕（连字幕）盖成一张脸，
//   来得太突然。所以这里默认只走父类，不再把名字转给 CardboardEyes。
//   （待机时的眼睛/左看右看/打哈欠那套仍然照旧，只跟空闲状态有关，和情绪无关。）
//   想恢复整屏情绪脸：把 kFullscreenEmotion 改成 true 即可，眼睛层逻辑一直留着。

#include "display/oled_display.h"
#include "cardboard_eyes.h"

class CardboardOledDisplay : public OledDisplay {
public:
    CardboardOledDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, int width,
                         int height, bool mirror_x, bool mirror_y, CardboardEyes* eyes)
        : OledDisplay(panel_io, panel, width, height, mirror_x, mirror_y), eyes_(eyes) {}

    static constexpr bool kFullscreenEmotion = false;   // 整屏情绪脸开关（见文件顶部说明）

    bool SetEmotion(const char* emotion) override {
        // 左下角小表情：上游实现，永远保留
        const bool ok = OledDisplay::SetEmotion(emotion);
        // 整屏表情脸：默认关。只写 volatile 序号，跨任务安全（眼睛层在 LVGL 任务里消费）
        if (kFullscreenEmotion && eyes_ != nullptr) {
            eyes_->SetEmotion(emotion);
        }
        return ok;
    }

private:
    CardboardEyes* eyes_;
};
