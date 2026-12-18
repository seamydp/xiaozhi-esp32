# 小纸壳机器人 · 完整固件源码（下载即编译）

基于 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32) v2.5.3 的**完整自包含源码**，已集成小纸壳机器人（ESP32-S3 N16R8 + SSD1306 128×64 黄蓝双色 OLED）板型与手绘表情包。

**clone 下来，装好 ESP-IDF，一条 `idf.py build` 就编译出可直接烧录、带表情的固件。** 不需要手动打补丁、不需要单独烧表情包。

---

## 一、这是给谁的

- 想自己编译 / 修改小纸壳固件的人
- 不想折腾" clone 上游 → 打补丁 → 拷板型 → 配环境 → 单独烧表情 "这一整套流程的人

如果你只想要现成固件拿去烧、不需要编译，请用配套测试站仓库 `cardboard-bot-s3` 里的 `tester/`（内含已编译好的 bin，网页点几下即烧）。

---

## 二、编译前准备（只做一次）

### 1. 安装 ESP-IDF v6.1.1

本工程要求 **ESP-IDF v6.1.1**（v2.5.3 要求 v6.0.1+，5.x 不支持）。按官方脚本安装：

**Windows（推荐用 ESP-IDF Tools Installer）：**

1. 下载 https://dl.espressif.com/dl/esp-idf/ 的 `esp-idf-tools-setup-online-*.exe`
2. 安装时选择 **v6.1.1**，并勾选"安装 ESP-IDF 命令行 / Python 虚拟环境"
3. 装完后在开始菜单打开 **"ESP-IDF v6.1.1 PowerShell"**（会自动配好环境）

**Linux / macOS：**

```bash
git clone -b v6.1.1 --recursive https://github.com/espressif/esp-idf.git $HOME/esp/esp-idf
cd $HOME/esp/esp-idf && ./install.sh esp32s3 && . ./export.sh
```

> 工具链装在哪都行，工程本身不依赖固定路径。

### 2. clone 本仓库

```bash
git clone https://github.com/seamydp/cardboard-bot-s3-firmware.git
cd cardboard-bot-s3-firmware
```

---

## 三、编译（一条命令）

在已加载 ESP-IDF 环境的终端里，进入工程根目录：

```bash
idf.py set-target esp32s3     # 首次编译执行一次
idf.py build
```

首次编译会：
- 根据 `dependencies.lock` 自动下载 74 个依赖组件（约 760 MB，需联网，只下一次）
- 把 `main/boards/cardboard-bot-s3/assets/face.bin`（手绘表情包，29 个状态）打包进 assets 分区

编译成功后产物在 `build/`：

| 文件 | 说明 |
|---|---|
| `build/xiaozhi.bin` | 主程序，烧到 `0x20000` |
| `build/generated_assets.bin` | 资源（含表情包），烧到 `0x800000` |
| `build/bootloader.bin` | 引导程序，烧到 `0x0` |
| `build/partition-table.bin` | 分区表，烧到 `0x8000` |
| `build/ota_data_initial.bin` | OTA 数据，烧到 `0xE000` |

---

## 四、烧录

**方式 A：命令行（装好 ESP-IDF 后）**

```bash
idf.py -p COM口 flash monitor     # Windows，COM口换成实际串口
# idf.py -p /dev/ttyUSB0 flash monitor   # Linux
```

`idf.py flash` 会自动把上面几个 bin 烧到各自分区，包括 assets（表情包）。

**方式 B：网页（不用装 ESP-IDF）**

打开配套测试站，第 08 步"烧正式固件"选本仓库 `build/` 下的 bin；或直接一键烧录测试站自带固件包。

---

## 五、验证表情包确实编译进去了

编译后检查 assets 分区表头是否包含 `face.bin`：

```bash
python -c "d=open('build/generated_assets.bin','rb').read(); print('face.bin 存在:', b'face.bin' in d)"
```

输出 `True` 即表示固件自带表情包，烧录后开机就是手绘那套脸。

---

## 六、改代码 / 改表情

### 改表情包（不用重编主程序）

- 用测试站 `cardboard-bot-s3/tester/` 的"第 09 步 表情游乐场"画好，导出 `face.bin`
- 覆盖本仓库 `main/boards/cardboard-bot-s3/assets/face.bin`
- 重新 `idf.py build`，或直接把新 face.bin 单独烧进 assets 分区（见测试站）

### 改板型代码

板型源码全在 `main/boards/cardboard-bot-s3/`：

| 文件 | 作用 |
|---|---|
| `cardboard_bot_board.cc` | 板级初始化、OLED 面板配置 |
| `cardboard_oled_display.h` | OLED 显示、情绪图标开关 |
| `cardboard_eyes.h` | 表情层：表情包解析、待机动画、眨眼、追手 |
| `cardboard_robot.h` | 触摸 / 红外 / 舵机控制与状态机 |
| `config.h` / `config.json` | 引脚定义、板型注册配置 |
| `assets/face.bin` | 手绘表情包（FAC1 格式，29 状态） |

上游注册改动仅两处，已包含在本仓库中：
- `main/CMakeLists.txt`：`BOARD_TYPE_CARDBOARD_BOT_S3` 分支 + `DEFAULT_ASSETS_EXTRA_FILES`
- `main/Kconfig.projbuild`：板型配置项

---

## 七、硬件接线

| 部件 | 接法 |
|---|---|
| MCU | ESP32-S3 N16R8（8MB Flash + 8MB PSRAM，OCT 模式） |
| OLED | SSD1306 128×64，上蓝白 / 下琥珀双色，SDA=GPIO8、SCL=GPIO9，I2C 0x3C |
| 触摸 | GPIO15（内部上拉，摸头 → 害羞） |
| 红外 | GPIO4 / GPIO5（手靠近 → 眼睛追手） |
| 舵机 | Pan=GPIO6、Tilt=GPIO7 |
| 音频 | ICS43434 麦克风 GPIO1/2/42；MAX98357A 功放 GPIO39/40/41 |
| BOOT | GPIO0 |

---

## 八、已知要点（改代码前先读）

- **屏幕极性**：`esp_lvgl_port` 单色转换是「亮 = 位 0」，SSD1306 默认 `0xA6` 是「位 1 点亮」，两者相反。面板必须保持 `0xA6`，自绘表情元素要反着上色（见 `cardboard_eyes.h` 顶部注释）。
- **双色屏是物理分区**：y=0..47 只能发蓝白光，y=48..63 只能发琥珀光，软件改不了。嘴画在下面就是黄色；网页预览按真实材料上色，所见即所得。
- **语音对话时**：整屏情绪脸已关闭（`kFullscreenEmotion = false`），只用上游自带的左下角 emoji。
- **待机表情循环**：正看 → 左看右看/抬头 → 无聊 → 打哈欠 → 打盹 25 秒 → 睁眼醒来 → 循环；摸头害羞、手靠近追手会打断。

---

## 九、来源与许可

- 基于 `78/xiaozhi-esp32`（MIT）与 `Liu-zhongxian/zongzhu-bot`（MIT）适配。
- 板型适配代码、表情包与网页工具沿用 MIT 许可；上游代码版权归各自作者。
- 本仓库相对上游的改动：新增 `main/boards/cardboard-bot-s3/` 板型、两处注册改动、内置表情包、锁定 `sdkconfig` / `dependencies.lock`。
