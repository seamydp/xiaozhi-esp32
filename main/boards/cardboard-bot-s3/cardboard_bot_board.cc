// 小纸壳机器人（ESP32-S3-DevKitC-1 N16R8）直连 xiaozhi.me 官方：I2S 麦克风 + I2S 功放 + 1.3" OLED，
// 照 bread-compact-wifi 的做法；舵机、红外、触摸的动作在 cardboard_robot.h。
// 移植自 zongzhu-bot 的 cardboard-bot-s3 板型，已去掉自建后端依赖（SeedDefaultOtaUrl）。
#include "wifi_board.h"
#include "audio/codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "mcp_server.h"
#include "application.h"
#include "boards/common/button.h"
#include "config.h"
#include "assets/lang_config.h"
#include "cardboard_eyes.h"
#include "cardboard_mood.h"
#include "cardboard_oled_display.h"
#include "cardboard_robot.h"

#include <cJSON.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <string>
#include <cstring>
#include <cmath>
#include <vector>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_ssd1306.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "CardboardBotBoard"

// 音频输出兜底（2026-12-13）
// ① NVS 里的 output_volume 曾经过低（被压成 10 ≈ 1% 幅度），表现为"有文字没声音"；
// ② 80 偏大：MAX98357A 是 15dB 固定增益 + 5V 供电，说话峰值顶到削顶，听起来像电流音/破音；
// ③ 60 又太小：幅度只有 80 的 56%（-5dB），4Ω 小喇叭现场几乎听不见。
// 折中固定 66（相对 80 约 -3.2dB），只写一次 NVS。
//
// ★ 开机提示音（BootBeep）是正式功能，用户明确要求保留，禁止删除 ★
//   它不只是"响一声"：里面调用 EnableOutput(true) 会真正 i2s_channel_enable(tx)，
//   把功放通路跑起来。之前没有这一步时，本板子会出现"屏幕有字、喇叭完全无声"。
//   删掉它会直接导致没有声音（2026-12-13 实测确认）。
class CardboardAudioCodec : public NoAudioCodecSimplex {
public:
    static constexpr int kFixedVolume = 66;

    CardboardAudioCodec(int in_rate, int out_rate, gpio_num_t spk_bclk, gpio_num_t spk_ws,
                        gpio_num_t spk_dout, gpio_num_t mic_sck, gpio_num_t mic_ws, gpio_num_t mic_din)
        : NoAudioCodecSimplex(in_rate, out_rate, spk_bclk, spk_ws, spk_dout, mic_sck, mic_ws, mic_din) {}

    void Start() override {
        NoAudioCodecSimplex::Start();   // 基类：从 NVS 读音量
        int vol = output_volume();
        if (vol != kFixedVolume) {
            SetOutputVolume(kFixedVolume);
            ESP_LOGW(TAG, "音量 %d -> %d（固定值，写回 NVS）", vol, kFixedVolume);
        } else {
            ESP_LOGI(TAG, "音量 %d", vol);
        }
        BootBeep();
    }

private:
    // ★ 正式功能，不是临时诊断：开机 880Hz 0.5 秒，用户要求保留。
    //   作用一：EnableOutput(true) 真正打开 I2S 输出通道（没有它就没声）。
    //   作用二：不经过网络和解码，直接验证功放 + 供电 + 喇叭这条硬件通路。
    void BootBeep() {
        constexpr float PI_F = 3.14159265358979323846f;
        const int kRate = AUDIO_OUTPUT_SAMPLE_RATE;
        const int n = kRate / 2;
        std::vector<int16_t> buf(n);
        for (int i = 0; i < n; i++) {
            float fade = 1.0f;                       // 首尾各 40ms 淡入淡出，避免"咔"声
            int edge = kRate / 25;
            if (i < edge) fade = (float)i / edge;
            if (i > n - edge) fade = (float)(n - i) / edge;
            buf[i] = (int16_t)(sinf(2.0f * PI_F * 880.0f * i / kRate) * 12000.0f * fade);
        }
        if (!output_enabled()) {
            EnableOutput(true);
        }
        int written = Write(buf.data(), n);
        vTaskDelay(pdMS_TO_TICKS(80));
        ESP_LOGW(TAG, "BOOT_BEEP vol=%d want=%d written=%d enabled=%d",
                 output_volume(), n, written, output_enabled() ? 1 : 0);
    }
};

class CardboardBotBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    CardboardRobot* robot_ = nullptr;
    CardboardEyes eyes_;
    uint32_t last_idle_sound_ms_ = 0;

    // 待机拟声（2026-12-18）：不唤醒小智也有声音回应。只在空闲(idle)时播，
    // 避免在听/说时自己的声音干扰唤醒与识别；1.2 秒内不重复（连摸时不会狂响）。
    // PlaySound 内部会开功放并启动自动关功放的 timer，播完自己会关，不用手动管。
    void PlayIdleSound(const std::string_view& ogg) {
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() != kDeviceStateIdle) return;
        const uint32_t now = esp_timer_get_time() / 1000;
        if (last_idle_sound_ms_ != 0 && now - last_idle_sound_ms_ < 1200) return;
        last_idle_sound_ms_ = now;
        app.GetAudioService().PlaySound(ogg);
        ESP_LOGI(TAG, "待机拟声播放（%u 字节）", (unsigned)ogg.size());
    }

    // 开机扫一遍 I2C（正着接、SDA/SCL 接反各一次），屏不亮时看日志分清是没接上还是接反、地址不对（2026-11-29）
    static void ScanI2c(gpio_num_t sda, gpio_num_t scl, const char* label) {
        i2c_master_bus_config_t config = {};
        config.i2c_port = (i2c_port_t)0;
        config.sda_io_num = sda;
        config.scl_io_num = scl;
        config.clk_source = I2C_CLK_SRC_DEFAULT;
        config.glitch_ignore_cnt = 7;
        config.flags.enable_internal_pullup = 1;
        i2c_master_bus_handle_t bus;
        if (i2c_new_master_bus(&config, &bus) != ESP_OK) return;
        std::string found;
        for (uint16_t addr = 0x08; addr < 0x78; addr++) {
            if (i2c_master_probe(bus, addr, 20) == ESP_OK) {
                char hex[8];
                snprintf(hex, sizeof(hex), " 0x%02X", addr);
                found += hex;
            }
        }
        i2c_del_master_bus(bus);
        ESP_LOGI(TAG, "I2C 扫描（%s，SDA=%d SCL=%d）：%s", label, sda, scl, found.empty() ? "没有设备回应" : found.c_str());
    }

    void InitializeDisplayI2c() {
        ScanI2c(DISPLAY_SDA_PIN, DISPLAY_SCL_PIN, "照接线");
        ScanI2c(DISPLAY_SCL_PIN, DISPLAY_SDA_PIN, "SDA/SCL 对调");
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeOledDisplay() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;
        // 只借用它的 draw_bitmap（按 page/column 写显存）；初始化序列下面自己发，
        // 官方 panel_init 会省掉 0xD5/0xD3/0xA4 且对比度只有 0x80，这块屏要完整序列才亮（2026-12-13）。
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));

        auto cmd0 = [this](uint8_t c) { esp_lcd_panel_io_tx_param(panel_io_, c, NULL, 0); };
        auto cmd1 = [this](uint8_t c, uint8_t p) { esp_lcd_panel_io_tx_param(panel_io_, c, &p, 1); };
        // —— 与 firmware-src/audio-test-idf/main/audio_test.c 的 oled_init() 逐条一致 ——
        cmd0(0xAE);          // 关显示
        cmd0(0x40);          // 起始行 0
        cmd0(0xA1);          // 段重映射（180° 之一）
        cmd0(0xC8);          // COM 扫描反向（180° 之二）
        cmd0(0xA4);          // 恢复显存显示
        // ★ 保持 0xA6（正色显示）—— 这是 2026-12-13 第二次踩坑后的结论，别再改成 0xA7：
        //   esp_lvgl_port 的单色转换 _lvgl_port_transform_monochrome() 按「亮 = 位 0、暗 = 位 1」写缓冲
        //   （lvgl9/esp_lvgl_port_disp.c：chroma_color（blue>16）? 清位 : 置位），而 SSD1306 显存是
        //   「位 1 = 点亮」→ 整个 LVGL 画面到屏上是**反的**（白变暗、黑变亮）。
        //   上游小智的 OLED 界面正是按这个"反着的"效果设计的：主题给的是浅底深字，
        //   屏上呈现深底亮字，也就是大家熟悉的小智脸。所以 0xA6 必须留，一开 0xA7，
        //   聊天界面的浅色底就整屏点亮（黄蓝屏上上蓝下黄），表情对了、文字界面全废。
        //   代价是：我们自己在 layer_top 上画的图形要"反着画"——要亮的用黑色、要暗的用白色，
        //   见 cardboard_eyes.h 顶部的说明。
        cmd0(0xA6);          // 正色显示：位 1 = 亮（配合上游"浅底深字 → 深底亮字"的整体观感）
        cmd1(0xD5, 0x80);    // 显示时钟分频
        cmd1(0xA8, 0x3F);    // 多路复用 1/64
        cmd1(0xD3, 0x00);    // 显示偏移
        cmd1(0x8D, 0x14);    // 开电荷泵（不用外部 VCC 的关键）
        cmd1(0x20, 0x00);    // 水平寻址模式
        cmd1(0xDA, 0x12);    // COM 引脚配置
        cmd1(0x81, 0xCF);    // 对比度（比默认 0x80 亮很多）
        cmd0(0xAF);          // 开显示

        // 点屏自检：整屏刷一次（0xA6 下位 1 = 亮，所以写 0xFF 才是「全亮」），
        // 开机应看到一闪亮的白光就说明面板/初始化真的通了。
        static uint8_t white[1024];
        memset(white, 0xFF, sizeof(white));
        esp_lcd_panel_draw_bitmap(panel_, 0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, white);

        // 子类只为把 SetEmotion 转给眼睛层（不动上游代码），行为与 OledDisplay 完全一致
        display_ = new CardboardOledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                           DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, &eyes_);
        ESP_LOGI(TAG, "OLED 已按验证过的完整序列初始化");
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    // 网关页面的舵机校准用（[user] 工具，AI 看不到），见 cardboard_robot.h 开头
    void InitializeTools() {
        McpServer::GetInstance().AddUserOnlyTool(
            "self.robot.calibrate",
            "Servo calibration for the gateway page. action: status, enter, default, custom, nudge, save, exit, "
            "stop, resume; pan/tilt: degrees for nudge.",
            PropertyList({Property("action", kPropertyTypeString),
                          Property("pan", kPropertyTypeInteger, 0, -10, 10),
                          Property("tilt", kPropertyTypeInteger, 0, -10, 10)}),
            [this](const PropertyList& properties) -> ReturnValue {
                return robot_->Calibrate(properties["action"].value<std::string>(),
                                         properties["pan"].value<int>(), properties["tilt"].value<int>());
            });

        // 语音命令看向：用户说"向左/右/上/下看"时，LLM 调用此工具转头并看向对应方向。
        // 用 AddTool（AI 可见），不是 user-only。
        McpServer::GetInstance().AddTool(
            "self.robot.look",
            "Control the robot head to look in a direction when the user asks to look left, right, up, "
            "down, or face front/center. Call this for commands like 'look left', 'turn right', 'look up', "
            "'look down', 'look at me/front'. Args: direction = left | right | up | down | center.",
            PropertyList({Property("direction", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ReturnValue {
                auto dir = properties["direction"].value<std::string>();
                return robot_->Look(dir);
            });

        // 拟人动作：让机器人说话时有身体的反应，更像活的。LLM 自己根据语境判断该不该调用。
        // nod（点头）：肯定、同意、确认、感谢、开心、夸奖对方时。
        McpServer::GetInstance().AddTool(
            "self.robot.nod",
            "Make the robot nod its head gently, like a real person nodding. Call this naturally during "
            "conversation when you agree, confirm, thank someone, praise, or say something affirmative "
            "(e.g. 'yes', 'sure', 'of course', '好的', '对', '没错', '谢谢'). You may call "
            "self.get_device_status first to sense my current mood before reacting. Use it to make the "
            "robot feel alive, but do not overuse it.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { return robot_->Nod(); });

        // shake（摇头）：否定、拒绝、不同意、困惑、无奈、不可思议时。
        McpServer::GetInstance().AddTool(
            "self.robot.shake",
            "Make the robot shake its head gently left-right, like a real person saying no. Call this "
            "naturally during conversation when you disagree, refuse, deny, feel puzzled or helpless "
            "(e.g. 'no', 'I don't think so', 'really?', '不行', '不是', '不知道', '无奈'). You may call "
            "self.get_device_status first to sense my current mood before reacting. Use it to make the "
            "robot feel alive, but do not overuse it.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { return robot_->Shake(); });

        // think（歪头思考）：思考、疑惑、好奇地打量时。
        McpServer::GetInstance().AddTool(
            "self.robot.think",
            "Make the robot tilt its head slightly as if thinking or curious. Call this when you are "
            "thinking, pondering, or reacting with curiosity (e.g. 'let me think', 'hmm', '让我想想', '好奇'). "
            "Use sparingly to make the robot feel alive.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { return robot_->Think(); });

        // 追光点小游戏（user-only，只有你能调）：开始/结束/查分。屏幕小球乱跑，头跟着盯，摸头抓到加分。
        McpServer::GetInstance().AddUserOnlyTool(
            "self.robot.game",
            "Play the chase-the-light game: 'start' begins it (a ball runs on screen, the head follows it, "
            "touch the head to catch it and score), 'stop' ends it, 'status' reports score/best.",
            PropertyList({Property("action", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ReturnValue {
                auto action = properties["action"].value<std::string>();
                return robot_->Game(action);
            });
    }

public:
    CardboardBotBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        robot_ = new CardboardRobot();  // 先把舵机信号拉低，上电不乱转
        InitializeDisplayI2c();
        InitializeOledDisplay();
        InitializeButtons();
        robot_->Start();
        // 眼睛层要等 OledDisplay 建好（lvgl_port_init 在里面）之后再挂到 lv_layer_top()
        eyes_.Attach();
        // 摸头 = 害羞 + 弹出「内心状态页」3 秒（energy/mood/bond），让看不见的状态变得可玩。
        // 两个请求都只写标志，真正的绘制在 eyes 的 LVGL 任务里做。
        robot_->SetPetCallback([this]() {
            eyes_.OnPet();
            eyes_.ShowStatus(3000);
            PlayIdleSound(Lang::Sounds::OGG_CBOT_HAPPY);   // 摸头：开心哼唧
        });
        // 连摸 5 下彩蛋：被挠痒痒的开心笑脸 + 咯咯声
        robot_->SetTickleCallback([this]() {
            eyes_.OnTickle();
            PlayIdleSound(Lang::Sounds::OGG_CBOT_TICKLE);
        });
        // 犯困打盹：低沉咕噜声（眼睛层在打盹启动时回调）
        eyes_.SetSleepCallback([this]() { PlayIdleSound(Lang::Sounds::OGG_CBOT_SLEEPY); });
        // 瞳孔跟手：表情包有 idle_l / idle_r 就按红外方向偏（在 LVGL 任务里被调用）
        eyes_.SetGazeSource([this]() { return robot_->GazeDir(); });
        InitializeTools();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static CardboardAudioCodec audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    // 把"持续内心"喂给 LLM：LLM 调 self.get_device_status 时会读到这些字段，
    // 于是它能说出"你怎么才来呀""我都有点困了"这类贴合处境的话（照 stackchan 板子的写法）。
    virtual std::string GetDeviceStatusJson() override {
        std::string base = WifiBoard::GetDeviceStatusJson();
        cJSON* root = cJSON_Parse(base.c_str());
        if (root == nullptr) {
            return base;   // 解析失败就把原样给回去，不让调用方拿不到状态
        }
        auto& mood = CardboardMood::GetInstance();
        auto* self = cJSON_CreateObject();
        cJSON_AddNumberToObject(self, "energy", mood.energy());
        cJSON_AddNumberToObject(self, "mood", mood.mood());
        cJSON_AddNumberToObject(self, "bond", mood.bond());
        cJSON_AddNumberToObject(self, "away_seconds", static_cast<double>(mood.away_seconds()));
        cJSON_AddStringToObject(self, "note",
            "These are my inner feelings 0-100: energy=alertness (low means sleepy), "
            "mood=how happy I feel, bond=how close I am to you, away_seconds=time since last interaction. "
            "Reflect them naturally in your tone if relevant.");
        cJSON_AddItemToObject(root, "self", self);
        char* out = cJSON_PrintUnformatted(root);
        std::string result = out != nullptr ? out : base;
        if (out != nullptr) cJSON_free(out);
        cJSON_Delete(root);
        return result;
    }
};

DECLARE_BOARD(CardboardBotBoard);
