#pragma once
// 小纸壳机器人的动作，照它的完整系统固件（S3源码/firmware/cardboard_bot_s3/cardboard_bot_s3.ino 第 06 步）：
// - 红外跟随：只遮一边就转过去（水平偏 35°）并抬头 8°；两边都遮就正对着抬头
// - 跟丢 1.2 s 后往最后看见的那边来回扫 ±25°（每 0.9 s 换向），5.4 s 还没有就回中
//   （宗主 2026-11-29 去掉了来回扫：实物上每次跟丢都要左右晃三下，看着像乱扭头；改成在原处多看 1.5 s 再慢慢回中）
// - 宗主加的红外防抖（2026-11-29）：读数稳定 100 ms 才算数，一个毛刺不会让它转头
// - 摸头（TTP223）点两下头：俯仰在中位和 +6° 之间每 0.3 s 换一次，2 s（宗主改成 +15°，6° 实物上看不出来，2026-11-28）
// - 舵机每 15 ms 向目标走 1°；水平 30–150°，俯仰 60–130°；SG90 脉宽 500–2400 us、50 Hz
// - 中位读原固件存在 NVS 的校准（命名空间 cbot：magic=0xCB0D、pan_c、tilt_c），没有就 90°
// 门控（2026-11-12 定，2026-12-18 调整）：空闲(Idle)和说话(Speaking)时跟随红外，听(Listening)时停舵机。
// - 听的时候停：舵机不嗡嗡响、不被麦克风收进去干扰识别；说完话回到空闲后从原地接着跟随。
// - 说话时也跟随：喇叭在放音，舵机噪音不会被识别到，所以对话中也能跟着手势摇头（2026-12-18 用户要求）。
// 校准（2026-11-28，照原工具的"舵机校准"面板，网关页面上点）：进入校准后不管在不在对话都通电，
// 回到 90°、每次微调 1°、保存（写回原固件同一个 NVS cbot）、返回正常运行；急停断开两路舵机信号，恢复后才动。
// 网关调 [user] 工具 self.robot.calibrate（AI 看不到），返回当前状态和摸头次数（后端看得到触摸有没有收到）。

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_random.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>

#include "application.h"
#include "config.h"
#include "cardboard_mood.h"
#include "cardboard_game.h"

class CardboardRobot {
    // 动作关键帧：相对舵机中位的偏移（度）+ 这一帧持续毫秒。
    // 结构体必须在用到它的成员函数签名之前定义（C++ 名字查找顺序）。
    struct ActionFrame { int16_t pan; int16_t tilt; uint16_t ms; };

public:
    CardboardRobot() {
        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_14_BIT;
        timer.timer_num = kTimer;
        timer.freq_hz = 50;
        timer.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer));
        // duty 0 = 信号一直低，舵机不出力（原固件 servoRelease）
        for (auto [gpio, channel] : {std::pair{SERVO_PAN_GPIO, kPanChannel}, std::pair{SERVO_TILT_GPIO, kTiltChannel}}) {
            ledc_channel_config_t ch = {};
            ch.gpio_num = gpio;
            ch.speed_mode = LEDC_LOW_SPEED_MODE;
            ch.channel = channel;
            ch.timer_sel = kTimer;
            ch.duty = 0;
            ESP_ERROR_CHECK(ledc_channel_config(&ch));
        }

        gpio_config_t ir = {};
        ir.pin_bit_mask = (1ULL << IR_LEFT_GPIO) | (1ULL << IR_RIGHT_GPIO);
        ir.mode = GPIO_MODE_INPUT;
        ir.pull_up_en = GPIO_PULLUP_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&ir));
        gpio_config_t touch = {};
        touch.pin_bit_mask = 1ULL << TOUCH_GPIO;
        touch.mode = GPIO_MODE_INPUT;
        // 改成内部上拉（2026-12-13）：TTP223 是推挽输出，上拉不影响它拉低；
        // 但如果模块是开漏/经三极管输出（有的板子是"触摸拉低"），原来配下拉会把它一直钉在 0，
        // 永远读不到变化 → 触摸完全没反应。上拉对两种模块都成立。
        touch.pull_up_en = GPIO_PULLUP_ENABLE;
        touch.pull_down_en = GPIO_PULLDOWN_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&touch));

        LoadCalibration();
        CardboardMood::GetInstance().Initialize();   // 持续内心：加载 NVS 状态（和校准分开的命名空间）
        pan_cur_ = pan_tgt_ = pan_center_;
        tilt_cur_ = tilt_tgt_ = tilt_center_;

        // 上电就把四个输入脚的真实电平打出来（2026-12-13）：判断"接没接上"和"模块空闲是几伏"，
        // 不用等 5 秒快照。触摸：TTP223 摸到时输出高；红外：被挡时输出低。
        ESP_LOGI(TAG, "输入脚初始电平 触摸(GPIO%d)=%d 左红外(GPIO%d)=%d 右红外(GPIO%d)=%d", (int)TOUCH_GPIO,
                 gpio_get_level(TOUCH_GPIO), (int)IR_LEFT_GPIO, gpio_get_level(IR_LEFT_GPIO),
                 (int)IR_RIGHT_GPIO, gpio_get_level(IR_RIGHT_GPIO));
    }

    // action: status | enter | default | custom | nudge | save | exit | stop | resume
    std::string Calibrate(const std::string& action, int dpan, int dtilt) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::string error;
        if (action == "enter") {
            calibrating_ = true;
            SetTargets(kDefaultCenter, kDefaultCenter);  // 先复位到 90°
        } else if (action == "default" || action == "custom" || action == "nudge" || action == "save") {
            if (!calibrating_) {
                error = "先点进入校准";
            } else if (action == "default") {
                SetTargets(kDefaultCenter, kDefaultCenter);
            } else if (action == "custom") {
                SetTargets(pan_center_, tilt_center_);
            } else if (action == "nudge") {
                SetTargets(pan_tgt_ + dpan, tilt_tgt_ + dtilt);
            } else if (!SaveCalibration(pan_tgt_, tilt_tgt_)) {
                error = "写入 NVS 失败";
            }
        } else if (action == "exit") {
            calibrating_ = false;
            SetState(kIdle);
            SetTargets(pan_center_, tilt_center_);
        } else if (action == "stop") {
            stopped_ = true;
            Release();
            SetTargets(pan_cur_, tilt_cur_);
        } else if (action == "resume") {
            stopped_ = false;
        } else if (action != "status") {
            error = "不认识的操作 " + action;
        }
        ESP_LOGI(TAG, "校准 %s：目标 %d/%d，中位 %d/%d%s", action.c_str(), pan_tgt_, tilt_tgt_, pan_center_,
                 tilt_center_, stopped_ ? "，急停中" : "");
        char json[256];
        snprintf(json, sizeof(json),
                 "{\"mode\":\"%s\",\"stopped\":%s,\"pan\":%d,\"tilt\":%d,\"pan_center\":%d,\"tilt_center\":%d,"
                 "\"calibrated\":%s,\"touches\":%d,\"touch\":%s,\"ir_left\":%s,\"ir_right\":%s,\"error\":\"%s\"}",
                 calibrating_ ? "calibrate" : "normal", stopped_ ? "true" : "false", pan_tgt_, tilt_tgt_,
                 pan_center_, tilt_center_, calibrated_ ? "true" : "false", touches_, touch_ ? "true" : "false",
                 ir_left_ ? "true" : "false", ir_right_ ? "true" : "false", error.c_str());
        return json;
    }

    void Start() {
        xTaskCreate([](void* arg) { static_cast<CardboardRobot*>(arg)->Loop(); }, "robot", 3072, this, 2, nullptr);
    }

    // 摸头时的额外反馈（板子里用来让 OLED 做出害羞的表情）。
    // 注意：回调在 robot 任务里执行，实现必须只写标志、不要直接操作 LVGL。
    void SetPetCallback(std::function<void()> cb) { pet_callback_ = std::move(cb); }

    // 连摸 5 下彩蛋的额外反馈（板子里让 OLED 做"被挠痒痒"的笑脸）。同样只写标志、不碰 LVGL。
    void SetTickleCallback(std::function<void()> cb) { tickle_callback_ = std::move(cb); }

    // 手在左还是右（-1 左 / +1 右 / 0 没手）。只读两个防抖后的布尔，给屏幕上的瞳孔跟手用，
    // 在 LVGL 任务里被调用；写的是 robot 任务，但 bool 单字节读写在 S3 上是原子的，抖动无所谓。
    int GazeDir() const {
        if (ir_left_ != ir_right_) {
            return ir_left_ ? -1 : 1;
        }
        return 0;
    }

    // 语音命令"向左/右/上/下看"：直接把舵机转到对应方向并保持 kLookHold，
    // 期间不受红外跟随干扰（Behave 里 kLook 分支优先），超时后自动回正常跟随。
    // 返回 true 表示命令已接受。由 MCP 工具 self.robot.look 调用。
    bool Look(const std::string& direction) {
        std::lock_guard<std::mutex> lock(mutex_);
        int pan = pan_center_, tilt = tilt_center_;
        if (direction == "left") {
            pan = pan_center_ - kTrackSwing;
        } else if (direction == "right") {
            pan = pan_center_ + kTrackSwing;
        } else if (direction == "up") {
            tilt = tilt_center_ + kTrackLift;
        } else if (direction == "down") {
            tilt = tilt_center_ - kTrackLift;
        } else if (direction == "center" || direction == "front") {
            // 回正，保持默认
        } else {
            ESP_LOGW(TAG, "不认识的看向方向：%s", direction.c_str());
            return false;
        }
        SetTargets(pan, tilt);
        look_until_ = Now() + kLookHold;
        SetState(kLook);
        ESP_LOGI(TAG, "语音命令看向 %s → pan=%d tilt=%d（保持 %u ms）", direction.c_str(), pan, tilt,
                 (unsigned)kLookHold);
        return true;
    }

    // 拟人动作：点头（肯定/同意/感谢）、摇头（否定/拒绝/困惑）、思考（歪头）。
    // 由 LLM 通过 MCP 工具 self.robot.nod / shake / think 调用。
    bool Nod() { return PlayAction(kNodFrames, sizeof(kNodFrames)/sizeof(kNodFrames[0]), "点头"); }
    bool Shake() { return PlayAction(kShakeFrames, sizeof(kShakeFrames)/sizeof(kShakeFrames[0]), "摇头"); }
    bool Think() { return PlayAction(kThinkFrames, sizeof(kThinkFrames)/sizeof(kThinkFrames[0]), "思考歪头"); }

    // 追光点互动游戏（user-only 工具 self.robot.game）：屏幕小球乱跑，头跟着盯，摸头抓到加分。
    std::string Game(const std::string& action) {
        std::lock_guard<std::mutex> lock(mutex_);
        return GameLocked(action);
    }
    bool GameActive() const { return CbotGame().active.load(); }

private:
    // Game 的持锁实现：调用方必须已持有 mutex_。Behave 里的本地机关（双手挡红外）
    // 已经在持锁状态，直接调这个免锁版本，避免 std::mutex 重复加锁死锁。
    std::string GameLocked(const std::string& action) {
        auto& g = CbotGame();
        if (action == "start") {
            LoadGameBest();
            g.score.store(0);
            g.ball_x.store(64);
            g.ball_y.store(32);
            game_seq_ = 0;
            game_next_ball_at_ = 0;
            g.active.store(true);
            ESP_LOGI(TAG, "追光点游戏开始（最高分 %d）", g.best.load());
        } else if (action == "stop") {
            g.active.store(false);
            SetState(kIdle);
            SetTargets(pan_center_, tilt_center_);
            ESP_LOGI(TAG, "追光点游戏结束，本局 %d 分", g.score.load());
        } else if (action == "catch") {
            // 由robot 内部"摸头抓到"调用保留位；外部通常不用
        }
        char json[128];
        snprintf(json, sizeof(json),
                      "{\"active\":%s,\"score\":%d,\"best\":%d,\"ball\":[%d,%d]}",
                      g.active.load() ? "true" : "false", g.score.load(), g.best.load(),
                      g.ball_x.load(), g.ball_y.load());
        return json;
    }

    // 真正启动动作帧序列；调用方必须已持有 mutex_（供 PlayAction 和 Loop 内调度共用）。
    bool StartActionLocked(const ActionFrame* frames, int count, const char* label) {
        if (stopped_ || calibrating_) return false;
        act_frames_ = frames;
        act_count_ = count;
        act_index_ = 0;
        act_frame_at_ = Now();
        look_until_ = 0;
        SetState(kAct);
        ESP_LOGI(TAG, "动作 %s（%d 帧）", label, count);
        return true;
    }

    // 外部 MCP 工具调用入口：自己加锁后转给 StartActionLocked。
    bool PlayAction(const ActionFrame* frames, int count, const char* label) {
        std::lock_guard<std::mutex> lock(mutex_);
        return StartActionLocked(frames, count, label);
    }

    // 排下一次空闲自发小动作：精力足间隔短（活泼），精力低间隔长（犯懒）。
    void ScheduleIdleAct() {
        const int e = CardboardMood::GetInstance().energy();
        uint32_t lo = kIdleActMinLo, span = kIdleActSpanLo;
        if (e >= 70) { lo = kIdleActMinHi; span = kIdleActSpanHi; }
        else if (e >= 40) { lo = 9000; span = 9000; }
        next_idle_act_at_ = Now() + lo + (esp_random() % span);
    }

    // ---- 追光点游戏 ----
    void LoadGameBest() {
        nvs_handle_t nvs;
        if (nvs_open("cbot_mood", NVS_READONLY, &nvs) != ESP_OK) return;
        int32_t best = 0;
        if (nvs_get_i32(nvs, "game_best", &best) == ESP_OK) {
            CbotGame().best.store(std::max(0, static_cast<int>(best)));
        }
        nvs_close(nvs);
    }
    void SaveGameBest(int best) {
        nvs_handle_t nvs;
        if (nvs_open("cbot_mood", NVS_READWRITE, &nvs) != ESP_OK) return;
        nvs_set_i32(nvs, "game_best", best);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
    // 每 1.1 秒把球移到一个新的随机位置（居中 20..108 / 12..52，别贴边看不见）。
    // 头跟着球：球在左就转左、在上就抬头，幅度比红外跟随温和些。
    void UpdateGameBall(uint32_t now) {
        auto& g = CbotGame();
        if (now >= game_next_ball_at_) {
            game_next_ball_at_ = now + 1100;
            g.ball_x.store(20 + esp_random() % 89);
            g.ball_y.store(12 + esp_random() % 41);
        }
        const int dx = g.ball_x.load() - 64;
        const int dy = 32 - g.ball_y.load();   // 屏幕 y 向下，抬头是 +
        SetTargets(pan_center_ + dx * kTrackSwing / 64, tilt_center_ + dy * kTrackLift / 32);
    }

    static constexpr const char* TAG = "CardboardRobot";
    static constexpr ledc_timer_t kTimer = LEDC_TIMER_1;
    static constexpr ledc_channel_t kPanChannel = LEDC_CHANNEL_2;
    static constexpr ledc_channel_t kTiltChannel = LEDC_CHANNEL_3;
    static constexpr int kDefaultCenter = 90;
    static constexpr int kPanMin = 30, kPanMax = 150, kTiltMin = 60, kTiltMax = 130;
    static constexpr int kTrackSwing = 35, kTrackLift = 24, kPetNod = 10;
    // kTrackLift 8 → 15 → 24（2026-12-13 夜）：实物上挡单边时水平转 35° 很明显，
    // 抬头 15° 用户仍反馈"幅度小"；15° 在 60–130 范围内安全，24°（90→114）也在范围内，
    // 抬头动作要抬头才看得见。kPetNod 20 → 15 → 10（2026-12-18 夜）：用户两次反馈摸头点头幅度偏大，
    // 最终定 10°（90↔100），含蓄不夸张。
    // 上限提醒：tilt_center_ 校准值若被调到 >110，+24 会撞 130 的软上限（SetTargets 会截住，不会烧机）。
    static constexpr uint32_t kIrSettle = 100, kLostHold = 2700;  // 跟丢 1.2 s 进 SEARCH，再停 1.5 s

    enum State { kIdle, kTrack, kSearch, kPet, kLook, kAct };
    static constexpr const char* kStateName[] = {"IDLE", "TRACK", "SEARCH", "PET", "LOOK", "ACT"};
    // 注：挠痒痒彩蛋和自发小动作都复用 kAct + 一次性帧序列，不单独占状态。
    // 语音命令看向：转过去后保持 kLookHold 毫秒再回正常跟随（够用户看清，又不会一直定住）。
    static constexpr uint32_t kLookHold = 3000;
    // 说话时的本地微动作间隔（兜底，避免 LLM 没触发时头一直不动）：3.5~5.5 s 随机。
    static constexpr uint32_t kMicroMin = 3500, kMicroSpan = 2000;

    // 点头/摇头幅度比红外跟随小一些，像"说话时的自然反应"而不是大幅甩头。
    static constexpr ActionFrame kNodFrames[] = {
        {0, -7, 200}, {0, 7, 200}, {0, -4, 170}, {0, 0, 220}};  // 点头：俯仰两个来回
    static constexpr ActionFrame kShakeFrames[] = {
        {-13, 0, 200}, {13, 0, 200}, {-8, 0, 170}, {0, 0, 220}};  // 摇头：水平两个来回
    static constexpr ActionFrame kThinkFrames[] = {
        {8, -3, 500}, {0, 0, 300}};  // 思考：微微歪头
    static constexpr ActionFrame kMicroNodFrames[] = {
        {0, -4, 220}, {0, 3, 200}, {0, 0, 220}};  // 含蓄小幅点头
    static constexpr ActionFrame kMicroTiltFrames[] = {
        {-6, 0, 260}, {0, 0, 240}};  // 含蓄微歪头
    // 连摸 5 下彩蛋：像被挠痒痒一样左右躲闪 + 缩脖子（幅度中等，别甩飞）
    static constexpr ActionFrame kTickleFrames[] = {
        {-16, -6, 130}, {15, -4, 130}, {-12, -8, 120}, {11, -5, 120}, {-7, -3, 110}, {0, 0, 240}};
    // 无目的小动作（没人理、空闲时自己来一下，像活物）：伸懒腰 / 打嗝 / 抖一下 / 好奇歪头
    static constexpr ActionFrame kStretchFrames[] = {
        {0, 14, 500}, {-10, 12, 260}, {10, 12, 260}, {0, 0, 400}};  // 伸懒腰：抬头再左右抻
    static constexpr ActionFrame kHiccupFrames[] = {
        {0, -9, 110}, {0, 0, 150}, {0, -6, 90}, {0, 0, 240}};        // 打嗝：猛地点两下
    static constexpr ActionFrame kShiverFrames[] = {
        {-9, 0, 80}, {8, 2, 80}, {-6, -2, 80}, {0, 0, 180}};         // 抖一下
    static constexpr ActionFrame kCuriousFrames[] = {
        {16, 8, 420}, {16, 8, 300}, {0, 0, 320}};                    // 好奇歪头盯一会儿

    static constexpr int kIrOnAcc = 45, kIrOffAcc = 10;   // 遮挡/移开的积分门槛（ms，见 AccumIr）
    static constexpr uint32_t kBothIrHoldMs = 1500;       // 左右红外同时挡住多久 → 开关追光点游戏
    static constexpr uint32_t kTouchGap = 300;
    // 连摸彩蛋：5 秒内连摸 5 下（含升降沿）触发挠痒痒
    static constexpr uint32_t kTickleWindowMs = 5000;
    static constexpr int kTickleCount = 5;
    // 空闲自发小动作间隔：精力高时更活跃（6~12 s），精力低时懒（14~26 s）
    static constexpr uint32_t kIdleActMinHi = 6000, kIdleActSpanHi = 6000;
    static constexpr uint32_t kIdleActMinLo = 14000, kIdleActSpanLo = 12000;
    // 开机调试窗口（2026-12-13）：正式固件只在空闲时才动舵机，而配网/连不上服务器/正在听的时候
    // 状态都不是 kDeviceStateIdle，摸触摸、挡红外全被门控掉，看起来就像"传感器坏了"。
    // 开机 20 秒内忽略状态门控直接做动作（快照里标「调试窗口」），整机验收不用先等联网。
    static constexpr uint32_t kDebugWindow = 20000;

    int pan_center_ = kDefaultCenter, tilt_center_ = kDefaultCenter;
    int pan_cur_, pan_tgt_, tilt_cur_, tilt_tgt_;
    bool enabled_ = false;
    bool ir_left_ = false, ir_right_ = false, touch_ = false, touch_raw_ = false;
    bool touch_inited_ = false;
    float ir_left_acc_ = 0, ir_right_acc_ = 0;
    uint32_t ir_left_t_ = 0, ir_right_t_ = 0;
    uint32_t touch_changed_at_ = 0, state_at_ = 0, last_seen_at_ = 0, step_at_ = 0;
    uint32_t boot_at_ = 0;
    uint32_t last_idle_log_at_ = 0;
    uint32_t look_until_ = 0;  // 语音命令看向保持到什么时候（0 = 没有命令在看）
    // 一次性动作序列（点头/摇头/思考/微动作）：指向帧数组，逐帧播放。
    const ActionFrame* act_frames_ = nullptr;
    int act_count_ = 0, act_index_ = 0;
    uint32_t act_frame_at_ = 0;       // 当前帧开始时间
    uint32_t next_micro_at_ = 0;      // 下一次本地微动作时间（0 = 还没排）
    uint32_t next_idle_act_at_ = 0;   // 下一次空闲自发小动作时间（0 = 还没排）
    uint32_t both_ir_since_ = 0;      // 左右红外同时被挡住的起点（0 = 没在挡）
    bool both_ir_latched_ = false;    // 本次长按已触发过开关，松开才复位
    uint32_t game_next_ball_at_ = 0;  // 追光点：下一次移动球的时间
    uint32_t game_seq_ = 0;           // 追光点：球的随机序列游标
    int micro_seq_ = 0;               // 微动作交替计数（点头/歪头轮换）
    int idle_act_seq_ = 0;            // 自发小动作轮换计数
    bool speaking_ = false;           // 当前是否在说话（Loop 里从设备状态同步，供微动作调度用）
    int last_side_ = 0;  // -1 左，1 右
    State state_ = kIdle;
    bool calibrating_ = false, stopped_ = false, calibrated_ = false;
    int touches_ = 0;  // 开机以来摸到几次，给网关看
    uint32_t pet_burst_first_ = 0;  // 连摸窗口的第一下时间
    int pet_burst_count_ = 0;       // 连摸窗口内累计次数
    std::function<void()> pet_callback_;
    std::function<void()> tickle_callback_;  // 连摸5下彩蛋：通知眼睛做笑脸
    std::mutex mutex_;

    static uint32_t Now() { return esp_timer_get_time() / 1000; }

    void LoadCalibration() {
        nvs_handle_t nvs;
        if (nvs_open("cbot", NVS_READONLY, &nvs) != ESP_OK) {
            ESP_LOGI(TAG, "中位：默认 %d/%d（没有原固件的校准）", pan_center_, tilt_center_);
            return;
        }
        uint32_t magic = 0;
        int32_t pan = kDefaultCenter, tilt = kDefaultCenter;
        if (nvs_get_u32(nvs, "magic", &magic) == ESP_OK && magic == 0xCB0D) {
            nvs_get_i32(nvs, "pan_c", &pan);
            nvs_get_i32(nvs, "tilt_c", &tilt);
            pan_center_ = std::clamp<int>(pan, kPanMin, kPanMax);
            tilt_center_ = std::clamp<int>(tilt, kTiltMin, kTiltMax);
            calibrated_ = true;
        }
        nvs_close(nvs);
        ESP_LOGI(TAG, "中位：%d/%d（%s）", pan_center_, tilt_center_, magic == 0xCB0D ? "原固件的校准" : "默认");
    }

    bool SaveCalibration(int pan, int tilt) {
        nvs_handle_t nvs;
        if (nvs_open("cbot", NVS_READWRITE, &nvs) != ESP_OK) return false;
        bool ok = nvs_set_u32(nvs, "magic", 0xCB0D) == ESP_OK && nvs_set_i32(nvs, "pan_c", pan) == ESP_OK &&
                  nvs_set_i32(nvs, "tilt_c", tilt) == ESP_OK && nvs_commit(nvs) == ESP_OK;
        nvs_close(nvs);
        if (ok) {
            pan_center_ = pan;
            tilt_center_ = tilt;
            calibrated_ = true;
        }
        return ok;
    }

    static uint32_t AngleToDuty(int angle) {
        const uint32_t us = 500 + std::clamp(angle, 0, 180) * (2400 - 500) / 180;
        return us * ((1UL << 14) - 1) / 20000UL;
    }

    void Write(ledc_channel_t channel, uint32_t duty) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
    }

    void Enable() {
        enabled_ = true;
        Write(kPanChannel, AngleToDuty(pan_cur_));
        Write(kTiltChannel, AngleToDuty(tilt_cur_));
    }

    void Release() {
        enabled_ = false;
        Write(kPanChannel, 0);
        Write(kTiltChannel, 0);
    }

    void SetTargets(int pan, int tilt) {
        pan_tgt_ = std::clamp(pan, kPanMin, kPanMax);
        tilt_tgt_ = std::clamp(tilt, kTiltMin, kTiltMax);
    }

    void SetState(State state) {
        if (state_ != state) {
            state_ = state;
            state_at_ = Now();
            ESP_LOGI(TAG, "%s（左红外 %d，右红外 %d，触摸 %d）", kStateName[state], ir_left_, ir_right_, touch_);
        }
    }

    // 红外防抖（2026-12-13 改）：原实现要求电平"稳定" 100 ms 才认，手指在模块前晃动时
    // 读数快速翻转、changed_at 被不断刷新，永远凑不满 100 ms → 明明模块绿灯在闪，代码却判定不到。
    // 改成积分：高电平按真实时长累加，低电平按半速衰减；累到 45 判为遮挡，掉到 10 以下判为移开。
    // 这样 50% 占空比的抖动也能累加出来，同时单次毛刺（几 ms）到不了 45，误触发反而更少。
    static void AccumIr(bool raw, uint32_t now, uint32_t& last_at, float& acc, bool& value) {
        const uint32_t d = last_at ? now - last_at : 0;
        last_at = now;
        acc += raw ? (float)d : -(float)d * 0.5f;
        if (acc < 0) acc = 0;
        if (acc > kIrOnAcc) acc = kIrOnAcc;
        if (!value && acc >= kIrOnAcc) value = true;
        if (value && acc <= kIrOffAcc) value = false;
    }

    // 触摸（2026-12-13 改）：上升沿、下降沿都算一次"摸"。
    // TTP223 有自锁模式：自锁时按一下变高、再按一下变低，如果只在上升沿触发，
    // 第二次开始就"怎么摸都没反应"（现象与实物一致）。两次之间至少隔 300 ms 防抖。
    void ReadTouch(uint32_t now, bool active) {
        const bool raw = gpio_get_level(TOUCH_GPIO) == 1;
        // 第一次读只记基准电平，不当成"摸了一下"：上拉后空闲电平可能是 1（触摸拉低的模块）
        if (!touch_inited_) {
            touch_inited_ = true;
            touch_raw_ = raw;
            ESP_LOGI(TAG, "触摸基准电平=%d（之后每次翻转都算一次摸）", raw ? 1 : 0);
            return;
        }
        if (raw == touch_raw_) return;
        // 电平一翻就立刻打一行（2026-12-13）：比 5 秒快照能看清"模块到底有没有输出变化"。
        // 距离上次翻转 <300ms 的抖动只打日志、不计数（TTP223 松手瞬间可能毛刺）。
        ESP_LOGW(TAG, "触摸电平 %d -> %d（距上次 %u ms）", touch_raw_ ? 1 : 0, raw ? 1 : 0,
                 touch_changed_at_ ? now - touch_changed_at_ : 0);
        touch_raw_ = raw;
        if (touch_changed_at_ && now - touch_changed_at_ < kTouchGap) return;
        touch_changed_at_ = now;
        touches_++;
        touch_ = raw;
        ESP_LOGI(TAG, "摸到了（第 %d 次，电平 %d）", touches_, raw ? 1 : 0);
        CardboardMood::GetInstance().OnPet();          // 持续内心：亲密度/心情上升

        // 追光点游戏中摸头 = 抓到：加分、刷新最高分、播抓到反馈，不再走下面的 PET/彩蛋。
        if (CbotGame().active.load()) {
            auto& g = CbotGame();
            const int sc = g.score.load() + 1;
            g.score.store(sc);
            if (sc > g.best.load()) {
                g.best.store(sc);
                SaveGameBest(sc);
            }
            game_next_ball_at_ = 0;   // 立刻换球，给"抓到了"的即时反馈
            ESP_LOGI(TAG, "★ 追光点抓到！本局 %d 分（最高 %d）", sc, g.best.load());
            if (tickle_callback_) tickle_callback_();   // 复用开心笑脸
            return;
        }

        // 连摸窗口：第一下记时间，窗口内累加；超出窗口重新开始。
        if (pet_burst_first_ == 0 || now - pet_burst_first_ > kTickleWindowMs) {
            pet_burst_first_ = now;
            pet_burst_count_ = 1;
        } else {
            pet_burst_count_++;
        }
        const bool tickle = pet_burst_count_ >= kTickleCount;
        if (tickle) {
            pet_burst_first_ = 0;   // 触发后清零，避免同一次连摸反复触发
            pet_burst_count_ = 0;
            ESP_LOGI(TAG, "★ 连摸彩蛋：%d 秒内摸了 %d 下，触发被挠痒痒！", kTickleWindowMs / 1000, kTickleCount);
            if (tickle_callback_) tickle_callback_();       // 笑脸
            if (active) StartActionLocked(kTickleFrames, sizeof(kTickleFrames)/sizeof(kTickleFrames[0]), "彩蛋·挠痒痒");
            return;
        }

        if (pet_callback_) pet_callback_();   // 屏幕害羞：不受舵机门控影响，摸到就给反馈
        // 连摸不重置点头：已经在 kPet 里就别再 SetState（SetState 内部虽只在新状态才重置 state_at_，
        // 这里显式挡一下，语义清楚）——一轮 2 秒的点头按第一次摸的时间走完，不会越摸越久。
        if (active && state_ != kPet) SetState(kPet);
    }

    void ReadSensors(uint32_t now, bool active) {
        AccumIr(gpio_get_level(IR_LEFT_GPIO) == 0, now, ir_left_t_, ir_left_acc_, ir_left_);
        AccumIr(gpio_get_level(IR_RIGHT_GPIO) == 0, now, ir_right_t_, ir_right_acc_, ir_right_);
        ReadTouch(now, active);
    }

    void Behave(uint32_t now) {
        // 本地机关：两只"眼睛"（左右红外）同时被挡住 1.5 秒 → 开关追光点游戏。
        // 控制台的 self.robot.game 是 user-only 工具，没有控制台时用这个物理入口也能玩。
        // latch 防止按住期间反复开关；松开（任一红外移开）才复位。
        if (ir_left_ && ir_right_) {
            if (both_ir_since_ == 0) both_ir_since_ = now;
            if (!both_ir_latched_ && now - both_ir_since_ >= kBothIrHoldMs) {
                both_ir_latched_ = true;
                GameLocked(CbotGame().active.load() ? "stop" : "start");
                ESP_LOGI(TAG, "双手挡红外机关：%s追光点游戏", CbotGame().active.load() ? "进入" : "退出");
            }
        } else {
            both_ir_since_ = 0;
            both_ir_latched_ = false;
        }
        // 追光点游戏优先：头一直盯着球，不受红外/自发动作干扰（摸头抓到在 ReadTouch 里处理）。
        if (CbotGame().active.load()) {
            SetState(kIdle);
            UpdateGameBall(now);
            return;
        }
        if (state_ == kPet) {
            // ★ 必须用 Now() 而不是主循环传进来的 now（2026-12-13 夜修）：
            // state_at_ 是在 SetState() 里用 Now() 写的，而 now 是这一轮循环开头取的，
            // 比 Now() 小几毫秒 → now - state_at_ 在 uint32_t 下溢成 42 亿 → 立刻满足 t>2000，
            // 点头 6 ms 就被踢回 IDLE（日志实测 PET 15197 → IDLE 15203）。用 Now() 保证单调递增。
            const uint32_t t = Now() - state_at_;
            SetTargets(pan_center_, tilt_center_ + ((t / 300) % 2 ? kPetNod : 0));
            if (t > 2000) SetState(kIdle);
            return;
        }
        if (state_ == kLook) {
            // 语音命令看向：保持目标角度不动，超时后回 IDLE 重新交给红外跟随。
            // 注意用 Now()（不是传进来的 now）避免和 look_until_ 之间几毫秒的下溢。
            if (Now() >= look_until_) {
                look_until_ = 0;
                SetState(kIdle);
                ESP_LOGI(TAG, "看向保持结束，恢复红外跟随");
            }
            return;  // 保持期间 SetTargets 已在 Look() 里设好，这里不覆盖
        }
        if (state_ == kAct) {
            // 一次性动作（点头/摇头/思考/微动作）：逐帧推进，每帧设置一个目标角度，
            // 由 Step() 平滑转过去。帧序列放完回 IDLE。
            const uint32_t t = Now() - act_frame_at_;
            if (act_frames_ != nullptr && act_index_ < act_count_) {
                if (t >= act_frames_[act_index_].ms) {
                    act_index_++;
                    act_frame_at_ = Now();
                }
            }
            if (act_frames_ == nullptr || act_index_ >= act_count_) {
                act_frames_ = nullptr;
                SetState(kIdle);
                next_micro_at_ = Now() + kMicroMin + (esp_random() % kMicroSpan);  // 排下一次微动作
                next_idle_act_at_ = 0;  // 让 idle 分支重新排自发动作（精力决定间隔）
                ESP_LOGI(TAG, "动作播完，恢复跟随（%u ms 后可能微动作）", (unsigned)(next_micro_at_ - Now()));
                return;
            }
            const ActionFrame& f = act_frames_[act_index_];
            SetTargets(pan_center_ + f.pan, tilt_center_ + f.tilt);
            return;
        }
        if (ir_left_ != ir_right_) {
            last_side_ = ir_left_ ? -1 : 1;
            last_seen_at_ = now;
            next_idle_act_at_ = 0;  // 有手靠近，取消待排的自发动作
            CardboardMood::GetInstance().OnInteract();   // 持续内心：刷新"有人理"
            SetState(kTrack);
            SetTargets(pan_center_ + last_side_ * kTrackSwing, tilt_center_ + kTrackLift);
            return;
        }
        if (ir_left_ && ir_right_) {
            last_seen_at_ = now;
            SetState(kTrack);
            SetTargets(pan_center_, tilt_center_ + kTrackLift);
            return;
        }
        if (state_ == kTrack && now - last_seen_at_ > 1200) SetState(kSearch);
        if (state_ == kSearch) {  // 停在最后看见的方向，不来回扫
            if (now - last_seen_at_ <= kLostHold) return;
            SetState(kIdle);
        }
        if (state_ != kTrack) {
            SetState(kIdle);
            // 说话中没人理、也没红外目标时，每隔几秒做一个含蓄的小动作（本地兜底，
            // 让 LLM 没调用 nod/shake 时头也不会一直僵着）。听(Listening)时不做。
            if (speaking_ && next_micro_at_ && Now() >= next_micro_at_) {
                next_micro_at_ = 0;
                if ((micro_seq_++ % 2) == 0) {
                    StartActionLocked(kMicroNodFrames, sizeof(kMicroNodFrames)/sizeof(kMicroNodFrames[0]), "微动作·点头");
                } else {
                    StartActionLocked(kMicroTiltFrames, sizeof(kMicroTiltFrames)/sizeof(kMicroTiltFrames[0]), "微动作·歪头");
                }
                return;
            }
            // 空闲自发小动作（2026-12-18）：没人理、没说话、纯待机时，隔一会儿自己来一下，
            // 像伸懒腰/打嗝/抖一下/好奇歪头。频率随 energy：精力足更活泼，困了就懒得动。
            if (!speaking_ && now - boot_at_ >= kDebugWindow) {
                if (next_idle_act_at_ == 0) {
                    ScheduleIdleAct();
                } else if (Now() >= next_idle_act_at_) {
                    next_idle_act_at_ = 0;
                    switch (idle_act_seq_++ % 4) {
                        case 0: StartActionLocked(kStretchFrames, sizeof(kStretchFrames)/sizeof(kStretchFrames[0]), "自发·伸懒腰"); break;
                        case 1: StartActionLocked(kHiccupFrames, sizeof(kHiccupFrames)/sizeof(kHiccupFrames[0]), "自发·打嗝"); break;
                        case 2: StartActionLocked(kShiverFrames, sizeof(kShiverFrames)/sizeof(kShiverFrames[0]), "自发·抖一下"); break;
                        default: StartActionLocked(kCuriousFrames, sizeof(kCuriousFrames)/sizeof(kCuriousFrames[0]), "自发·好奇歪头"); break;
                    }
                    return;
                }
            }
            SetTargets(pan_center_, tilt_center_);
        }
    }

    void Step(uint32_t now) {
        if (!enabled_ || now - step_at_ < 15) return;  // 断电时不走，免得恢复时一下跳过去
        step_at_ = now;
        bool moved = false;
        if (pan_cur_ != pan_tgt_) { pan_cur_ += pan_cur_ < pan_tgt_ ? 1 : -1; moved = true; }
        if (tilt_cur_ != tilt_tgt_) { tilt_cur_ += tilt_cur_ < tilt_tgt_ ? 1 : -1; moved = true; }
        if (enabled_ && moved) {
            Write(kPanChannel, AngleToDuty(pan_cur_));
            Write(kTiltChannel, AngleToDuty(tilt_cur_));
        }
    }

    // 开机舵机自检（2026-12-13 加）：不依赖网络、不依赖设备状态，直接让两个舵机各走一小段。
    // 目的：把"舵机供电/信号/共地通不通"和"动作逻辑有没有被状态门控"分开。
    // 幅度只有约 10°，装着舵盘和头也是安全的；走完立刻断开信号（duty 0）。
    void SelfTest() {
        const int pan0 = std::clamp(pan_center_, kPanMin + 12, kPanMax - 12);
        const int tilt0 = std::clamp(tilt_center_, kTiltMin + 8, kTiltMax - 8);
        pan_cur_ = pan_tgt_ = pan0;
        tilt_cur_ = tilt_tgt_ = tilt0;
        Enable();
        vTaskDelay(pdMS_TO_TICKS(300));
        for (int i = 0; i < 10; i++) {      // 水平：向右 10° 再回中
            pan_cur_++;
            Write(kPanChannel, AngleToDuty(pan_cur_));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        for (int i = 0; i < 10; i++) {
            pan_cur_--;
            Write(kPanChannel, AngleToDuty(pan_cur_));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        for (int i = 0; i < 12; i++) {      // 俯仰：抬头 12° 再回中（6° 实物看不出来，加大）
            tilt_cur_++;
            Write(kTiltChannel, AngleToDuty(tilt_cur_));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        for (int i = 0; i < 12; i++) {
            tilt_cur_--;
            Write(kTiltChannel, AngleToDuty(tilt_cur_));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        vTaskDelay(pdMS_TO_TICKS(150));
        Release();
        ESP_LOGW(TAG, "SERVO_SELFTEST done pan=%d tilt=%d", pan_cur_, tilt_cur_);
    }

    void Loop() {
        SelfTest();
        boot_at_ = Now();
        ESP_LOGW(TAG, "调试窗口 %u 秒：期间不管设备状态，摸触摸 / 挡红外都直接动（不用先连服务器）",
                 (unsigned)(kDebugWindow / 1000));
        while (true) {
            const uint32_t now = Now();
            const auto device_state = Application::GetInstance().GetDeviceState();
            const bool idle = device_state == kDeviceStateIdle;
            // 说话时（Speaking=6）喇叭在放音，舵机转动不会被麦克风收进去 → 恢复红外跟随。
            // 听你说话时（Listening=5）仍停舵机，避免嗡嗡声干扰语音识别。
            const bool speaking = device_state == kDeviceStateSpeaking;
            const bool debugging = now - boot_at_ < kDebugWindow;
            std::unique_lock<std::mutex> lock(mutex_);
            // 看向/拟人动作（kLook/kAct）是一次性明确动作：即便此刻切到 Listening，也要让它们播完，
            // 不能被"听的时候停舵机"门控打断。所以把这两个状态并进 active。
            const bool busy = state_ == kLook || state_ == kAct;
            const bool active = ((idle || speaking || debugging || busy) && !calibrating_ && !stopped_);
            // 同步说话状态给微动作调度；刚进入说话时排第一次含蓄微动作（1~2 s 后）。
            if (speaking && !speaking_) {
                CardboardMood::GetInstance().OnTalk();      // 持续内心：聊天耗神、心情微升、刷新"见过面"
                next_micro_at_ = now + 1200 + (esp_random() % 800);
                next_idle_act_at_ = 0;                      // 说话了就不做空闲自发动作
            }
            CardboardMood::GetInstance().Tick();            // 持续内心：衰减 + 定期写 NVS（内部节流）
            if (!speaking) {
                next_micro_at_ = 0;  // 不在说话就不做微动作
            }
            speaking_ = speaking;
            ReadSensors(now, active);
            if (stopped_) {
                // 急停：信号已断，什么都不做
            } else if (calibrating_) {
                if (!enabled_) Enable();  // 校准时对话中也通电
            } else if (active) {
                if (!enabled_) {
                    Enable();
                    ESP_LOGI(TAG, "空闲/说话中，舵机开始动（状态=%d）", (int)device_state);
                }
                Behave(now);
            } else if (enabled_) {
                SetTargets(pan_cur_, tilt_cur_);  // 停在原地
                SetState(kIdle);
                Release();
                ESP_LOGI(TAG, "在听（状态=%d），舵机停住、断开信号", (int)device_state);
            }
            Step(now);
            // 每 5 秒打一次传感器快照：把"读到没读到"和"被状态门控"分开。
            // 设备状态：3=空闲、5=在听(停)、6=在说(跟随)；触摸原始=1 表示 GPIO15 当前高电平。
            if (now - last_idle_log_at_ > 5000) {
                last_idle_log_at_ = now;
                ESP_LOGI(TAG, "快照 状态=%d 左红外=%d 右红外=%d 触摸原始=%d 摸到%d次 %s%s pan=%d tilt=%d",
                         (int)device_state, ir_left_ ? 1 : 0,
                         ir_right_ ? 1 : 0, gpio_get_level(TOUCH_GPIO) == 1 ? 1 : 0, touches_,
                         active ? "运行" : "禁用", debugging ? "（调试窗口）" : "", pan_cur_, tilt_cur_);
            }
            lock.unlock();
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
};
