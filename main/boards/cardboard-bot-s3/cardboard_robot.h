#pragma once
// 小纸壳机器人的动作，照它的完整系统固件（S3源码/firmware/cardboard_bot_s3/cardboard_bot_s3.ino 第 06 步）：
// - 红外跟随：只遮一边就转过去（水平偏 35°）并抬头 8°；两边都遮就正对着抬头
// - 跟丢 1.2 s 后往最后看见的那边来回扫 ±25°（每 0.9 s 换向），5.4 s 还没有就回中
//   （宗主 2026-11-29 去掉了来回扫：实物上每次跟丢都要左右晃三下，看着像乱扭头；改成在原处多看 1.5 s 再慢慢回中）
// - 宗主加的红外防抖（2026-11-29）：读数稳定 100 ms 才算数，一个毛刺不会让它转头
// - 摸头（TTP223）点两下头：俯仰在中位和 +6° 之间每 0.3 s 换一次，2 s（宗主改成 +15°，6° 实物上看不出来，2026-11-28）
// - 舵机每 15 ms 向目标走 1°；水平 30–150°，俯仰 60–130°；SG90 脉宽 500–2400 us、50 Hz
// - 中位读原固件存在 NVS 的校准（命名空间 cbot：magic=0xCB0D、pan_c、tilt_c），没有就 90°
// 宗主加的（2026-11-12 你定）：只在空闲时动；一开始听或说就停在原地并断开舵机信号（不嗡嗡响、不被麦克风收进去），
// 回到空闲后从原地慢慢回中再接着跟随。
// 校准（2026-11-28，照原工具的"舵机校准"面板，网关页面上点）：进入校准后不管在不在对话都通电，
// 回到 90°、每次微调 1°、保存（写回原固件同一个 NVS cbot）、返回正常运行；急停断开两路舵机信号，恢复后才动。
// 网关调 [user] 工具 self.robot.calibrate（AI 看不到），返回当前状态和摸头次数（后端看得到触摸有没有收到）。

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs.h>

#include <algorithm>
#include <functional>
#include <mutex>
#include <string>

#include "application.h"
#include "config.h"

class CardboardRobot {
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

    // 手在左还是右（-1 左 / +1 右 / 0 没手）。只读两个防抖后的布尔，给屏幕上的瞳孔跟手用，
    // 在 LVGL 任务里被调用；写的是 robot 任务，但 bool 单字节读写在 S3 上是原子的，抖动无所谓。
    int GazeDir() const {
        if (ir_left_ != ir_right_) {
            return ir_left_ ? -1 : 1;
        }
        return 0;
    }

private:
    static constexpr const char* TAG = "CardboardRobot";
    static constexpr ledc_timer_t kTimer = LEDC_TIMER_1;
    static constexpr ledc_channel_t kPanChannel = LEDC_CHANNEL_2;
    static constexpr ledc_channel_t kTiltChannel = LEDC_CHANNEL_3;
    static constexpr int kDefaultCenter = 90;
    static constexpr int kPanMin = 30, kPanMax = 150, kTiltMin = 60, kTiltMax = 130;
    static constexpr int kTrackSwing = 35, kTrackLift = 24, kPetNod = 20;
    // kTrackLift 8 → 15 → 24（2026-12-13 夜）：实物上挡单边时水平转 35° 很明显，
    // 抬头 15° 用户仍反馈"幅度小"；15° 在 60–130 范围内安全，24°（90→114）也在范围内，
    // 抬头动作要抬头才看得见。kPetNod 同步 15 → 20（摸头点头，90↔110）。
    // 上限提醒：tilt_center_ 校准值若被调到 >110，+24 会撞 130 的软上限（SetTargets 会截住，不会烧机）。
    static constexpr uint32_t kIrSettle = 100, kLostHold = 2700;  // 跟丢 1.2 s 进 SEARCH，再停 1.5 s

    enum State { kIdle, kTrack, kSearch, kPet };
    static constexpr const char* kStateName[] = {"IDLE", "TRACK", "SEARCH", "PET"};

    static constexpr int kIrOnAcc = 45, kIrOffAcc = 10;   // 遮挡/移开的积分门槛（ms，见 AccumIr）
    static constexpr uint32_t kTouchGap = 300;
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
    int last_side_ = 0;  // -1 左，1 右
    State state_ = kIdle;
    bool calibrating_ = false, stopped_ = false, calibrated_ = false;
    int touches_ = 0;  // 开机以来摸到几次，给网关看
    std::function<void()> pet_callback_;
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
        if (pet_callback_) pet_callback_();   // 屏幕害羞：不受舵机门控影响，摸到就给反馈
        if (active) SetState(kPet);
    }

    void ReadSensors(uint32_t now, bool active) {
        AccumIr(gpio_get_level(IR_LEFT_GPIO) == 0, now, ir_left_t_, ir_left_acc_, ir_left_);
        AccumIr(gpio_get_level(IR_RIGHT_GPIO) == 0, now, ir_right_t_, ir_right_acc_, ir_right_);
        ReadTouch(now, active);
    }

    void Behave(uint32_t now) {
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
        if (ir_left_ != ir_right_) {
            last_side_ = ir_left_ ? -1 : 1;
            last_seen_at_ = now;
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
            const bool idle = Application::GetInstance().GetDeviceState() == kDeviceStateIdle;
            const bool debugging = now - boot_at_ < kDebugWindow;
            std::unique_lock<std::mutex> lock(mutex_);
            const bool active = (idle || debugging) && !calibrating_ && !stopped_;
            ReadSensors(now, active);
            if (stopped_) {
                // 急停：信号已断，什么都不做
            } else if (calibrating_) {
                if (!enabled_) Enable();  // 校准时对话中也通电
            } else if (active) {
                if (!enabled_) {
                    Enable();
                    ESP_LOGI(TAG, "空闲，舵机开始动");
                }
                Behave(now);
            } else if (enabled_) {
                SetTargets(pan_cur_, tilt_cur_);  // 停在原地
                SetState(kIdle);
                Release();
                ESP_LOGI(TAG, "在听或在说（状态=%d），舵机停住、断开信号",
                         (int)Application::GetInstance().GetDeviceState());
            }
            Step(now);
            // 每 5 秒打一次传感器快照（2026-12-13）：把"读到没读到"和"被状态门控"分开。
            // 设备状态 3 = 空闲（只有空闲才动）；触摸原始=1 表示 GPIO15 当前高电平（摸到/模块空闲为高）。
            if (now - last_idle_log_at_ > 5000) {
                last_idle_log_at_ = now;
                ESP_LOGI(TAG, "快照 状态=%d 左红外=%d 右红外=%d 触摸原始=%d 摸到%d次 %s%s pan=%d tilt=%d",
                         (int)Application::GetInstance().GetDeviceState(), ir_left_ ? 1 : 0,
                         ir_right_ ? 1 : 0, gpio_get_level(TOUCH_GPIO) == 1 ? 1 : 0, touches_,
                         active ? "运行" : "禁用", debugging ? "（调试窗口）" : "", pan_cur_, tilt_cur_);
            }
            lock.unlock();
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
};
