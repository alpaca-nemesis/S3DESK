#include <Arduino.h>
#include <WiFi.h>
#include <U8g2lib.h>
#include <Wire.h>

// 引入 FreeRTOS 与 S3 底层寄存器头文件（确保编译通过）
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#ifndef GPIO_PIN_REG
#define GPIO_PIN_REG(n) (GPIO_PIN0_REG + (n) * 4)
#endif

// 引入本地隐私配置文件（需复制 config.h.example 并重命名为 config.h）
#include "config.h"

// ================= 路由器与巴法云配置 =================
const char* ssid       = const_ssid;
const char* password   = const_password;
const char* server_url = "bemfa.com";
const int server_port  = 8344;
String accessKey       = const_accessKey;
String topic1          = const_topic1;                         

// ================= 全新安全 GPIO 引脚定义（避开 3~14 雷区） =================
#define SCL_IN      15  // 接电机主控 SCL
#define SDA_IN      16  // 接电机主控 SDA
#define OLED_SCL    17  // 接 OLED 屏 SCL
#define OLED_SDA    18  // 接 OLED 屏 SDA

struct DebounceButton {
    uint8_t pin; uint8_t press_code; bool last_raw_state; bool stable_state; unsigned long last_debounce_time; const char* name;
};

// 6个物理按键：一端接GPIO，另一端通通接 GND
DebounceButton buttons[6] = {
    {35, 0x5F, HIGH, HIGH, 0, "挡位 1"},
    {36, 0x6F, HIGH, HIGH, 0, "挡位 2"},
    {37, 0x57, HIGH, HIGH, 0, "挡位 3"},
    {38, 0x67, HIGH, HIGH, 0, "挡位 4"},
    {39, 0x47, HIGH, HIGH, 0, "向上键"},
    {40, 0x4F, HIGH, HIGH, 0, "向下键"}
};

const unsigned long DEBOUNCE_DELAY = 25; 

// 标准硬件 I2C 构造函数驱动 1.3寸 SH1106 屏
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// 软件 I2C 从机状态定义
enum I2CSlaveState {
    STATE_ADDR,
    STATE_ADDR_ACK,
    STATE_RX_DATA,
    STATE_RX_DATA_ACK,
    STATE_TX_DATA,
    STATE_TX_DATA_ACK
};

volatile uint8_t display_ram[4] = {0};   
volatile uint8_t current_key_code = 0x2E; 
volatile bool data_updated = false;       
volatile uint32_t key_read_count = 0;
volatile uint32_t display_write_count = 0;
volatile uint32_t isr_trigger_count = 0;
volatile uint32_t transaction_count = 0;
volatile uint8_t last_received_addr = 0x00;

WiFiClient client;
unsigned long last_heartbeat_time = 0;
const unsigned long HEARTBEAT_INTERVAL = 45000; 
String iot_rx_buffer = ""; 

// 远程小爱控制虚拟按键变量
volatile unsigned long v_trigger_time = 0; 
volatile uint8_t v_key_code = 0x00;        

// 屏幕节能控制变量
unsigned long screen_off_time = 0; 
bool is_screen_on = true;          

// ================= 屏幕平滑显示与过滤缓冲变量 =================
float target_height = 0.0f;
float current_display_height = 0.0f;
bool is_target_numeric = false;
bool has_valid_height = false;
char current_non_numeric_str[16] = "---";

// 使用高速硬件寄存器进行 SCL/SDA 读取
inline bool getSCL() { return (REG_READ(GPIO_IN_REG) & (1 << SCL_IN)) != 0; }
inline bool getSDA() { return (REG_READ(GPIO_IN_REG) & (1 << SDA_IN)) != 0; }

// 使用高速 W1TC/W1TS 硬件寄存器写入（仅限 SDA_IN）
// SDA_IN 已被配置为开漏输出模式：
// - 清零输出寄存器（W1TC）会拉低 SDA 信号线 (LOW)
// - 置位输出寄存器（W1TS）会释放 SDA 信号线，靠上拉电阻使其恢复高电平 (FLOAT / HIGH)
inline void setSDALow() { REG_WRITE(GPIO_OUT_W1TC_REG, (1 << SDA_IN)); }
inline void setSDAFloat() { REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN)); }

// ================= Core 0 硬件中断：负责唤醒通信内核 =================
void IRAM_ATTR onSdaFallingInterrupt() {
    isr_trigger_count++;
    
    // 快速在寄存器层面禁用 SDA 中断，防止在事务处理期间重复进入 ISR
    REG_WRITE(GPIO_PIN_REG(SDA_IN), REG_READ(GPIO_PIN_REG(SDA_IN)) & ~(0x7 << 7));

    // 进入高速软件轮询接收/发送 I2C 数据包
    I2CSlaveState state = STATE_ADDR;
    uint8_t bit_cnt = 0;
    uint8_t rx_data = 0;
    uint8_t tx_data = 0;
    uint8_t active_addr = 0;
    bool last_scl = true;
    bool last_sda = false; 
    uint32_t timeout_counter = 0;
    bool bus_active = true;

    while (bus_active) {
        // 使用循环计数器进行超时保护，避免调用慢速的 esp_timer_get_time()
        timeout_counter++;
        if (timeout_counter > 5000) break; // 超时退出
        
        bool scl = (REG_READ(GPIO_IN_REG) & (1 << SCL_IN)) != 0;
        bool sda = (REG_READ(GPIO_IN_REG) & (1 << SDA_IN)) != 0;

        // I2C Stop 信号判定：在 SCL 处于高电平时，SDA 发生上升沿
        if (scl && !last_sda && sda) {
            bus_active = false;
            continue;
        }

        // SCL 上升沿检测：读取数据
        if (!last_scl && scl) {
            timeout_counter = 0; // 重置超时计数器
            if (state == STATE_ADDR || state == STATE_RX_DATA) {
                rx_data = (rx_data << 1) | (sda ? 1 : 0);
                bit_cnt++;
            }
        }

        // SCL 下降沿检测：设置发送数据或回应 ACK
        if (last_scl && !scl) {
            timeout_counter = 0; // 重置超时计数器
            if (state == STATE_ADDR) {
                if (bit_cnt == 8) { 
                    active_addr = rx_data;
                    last_received_addr = active_addr;
                    transaction_count++;
                    // 校验是否是与 TM1650 相关的从机地址 (0x48, 0x49, 0x68 ~ 0x6E)
                    if (active_addr == 0x48 || active_addr == 0x49 || (0x68 <= active_addr && active_addr <= 0x6E)) {
                        REG_WRITE(GPIO_OUT_W1TC_REG, (1 << SDA_IN)); // 拉低 SDA 回应 ACK
                        bit_cnt = 9; 
                        state = STATE_ADDR_ACK;
                    } else {
                        bus_active = false;
                    }
                } 
            } 
            else if (state == STATE_ADDR_ACK) {
                if (active_addr == 0x49) {
                    key_read_count++;
                    state = STATE_TX_DATA;
                    bit_cnt = 0;
                    tx_data = current_key_code;
                    // 时序核心：在第9个时钟下降沿后，必须立即把第一个数据位 (MSB) 放到总线上
                    if (tx_data & 0x80) REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN)); else REG_WRITE(GPIO_OUT_W1TC_REG, (1 << SDA_IN));
                    tx_data <<= 1;
                    bit_cnt++;
                } else {
                    REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN)); // 释放 ACK
                    state = STATE_RX_DATA;
                    bit_cnt = 0;
                    rx_data = 0;
                }
            }
            else if (state == STATE_RX_DATA) { 
                if (bit_cnt == 8) { 
                    // 数据接收完成，分发到对应显示缓存
                    if (active_addr == 0x68) { display_ram[0] = rx_data; data_updated = true; display_write_count++; } 
                    else if (active_addr == 0x6A) { display_ram[1] = rx_data; data_updated = true; display_write_count++; } 
                    else if (active_addr == 0x6C) { display_ram[2] = rx_data; data_updated = true; display_write_count++; } 
                    else if (active_addr == 0x6E) { display_ram[3] = rx_data; data_updated = true; display_write_count++; } 
                    
                    REG_WRITE(GPIO_OUT_W1TC_REG, (1 << SDA_IN)); // 拉低 SDA 回应数据 ACK
                    bit_cnt = 9;
                    state = STATE_RX_DATA_ACK;
                }
            }
            else if (state == STATE_RX_DATA_ACK) {
                REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN)); // 释放 ACK
                state = STATE_RX_DATA;
                bit_cnt = 0;
                rx_data = 0;
            }
            else if (state == STATE_TX_DATA) { 
                if (bit_cnt < 8) {
                    if (tx_data & 0x80) REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN)); else REG_WRITE(GPIO_OUT_W1TC_REG, (1 << SDA_IN));
                    tx_data <<= 1;
                    bit_cnt++;
                } else {
                    REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN)); // 释放 SDA
                    state = STATE_TX_DATA_ACK;
                }
            }
            else if (state == STATE_TX_DATA_ACK) {
                bus_active = false;
            }
        }
        last_scl = scl; 
        last_sda = sda;
    }

    // 强力释放 SDA 总线
    REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN));

    // 清除 SDA 引脚的中断状态挂起位，防止事务期间产生的电平在开启中断后直接触发
    if (SDA_IN < 32) {
        REG_WRITE(GPIO_STATUS_W1TC_REG, (1 << SDA_IN));
    } else {
        REG_WRITE(GPIO_STATUS1_W1TC_REG, (1 << (SDA_IN - 32)));
    }

    // 重新启用 SDA 下降沿中断 (2 << 7)
    REG_WRITE(GPIO_PIN_REG(SDA_IN), (REG_READ(GPIO_PIN_REG(SDA_IN)) & ~(0x7 << 7)) | (2 << 7));
}



// 共阴极数码管段码 -> 字符转换 (带字母及常用状态码支持)
char decodeSegment(uint8_t seg) {
    // 捷昌手控器数码管乱序引脚映射还原 (基于物理接线表)
    uint8_t a = (seg >> 1) & 1;
    uint8_t b = (seg >> 2) & 1;
    uint8_t c = (seg >> 6) & 1;
    uint8_t d = (seg >> 4) & 1;
    uint8_t e = (seg >> 3) & 1;
    uint8_t f = (seg >> 0) & 1;
    uint8_t g = (seg >> 7) & 1;
    
    // 重组为标准 TM1650 段码格式 (A=bit0, B=bit1, C=bit2, D=bit3, E=bit4, F=bit5, G=bit6)
    uint8_t std_seg = (a << 0) | (b << 1) | (c << 2) | (d << 3) | (e << 4) | (f << 5) | (g << 6);

    switch (std_seg) { 
        // 0-9 数字
        case 0x3F: return '0'; case 0x06: return '1'; case 0x5B: return '2';
        case 0x4F: return '3'; case 0x66: return '4'; case 0x6D: return '5';
        case 0x7D: return '6'; case 0x07: return '7'; case 0x7F: return '8';
        case 0x6F: return '9'; 
        // 常见状态与错误字母
        case 0x40: return '-'; // 减号/横杠
        case 0x77: return 'A'; // A
        case 0x7C: return 'b'; // b
        case 0x39: return 'C'; // C (常亮/锁定状态或错误)
        case 0x58: return 'c'; // c
        case 0x5E: return 'd'; // d
        case 0x79: return 'E'; // E (Error)
        case 0x71: return 'F'; // F
        case 0x76: return 'H'; // H (High)
        case 0x74: return 'h'; // h
        case 0x38: return 'L'; // L (Low/Lock)
        case 0x54: return 'n'; // n
        case 0x5C: return 'o'; // o
        case 0x73: return 'P'; // P (Preset/Program)
        case 0x50: return 'r'; // r (Reset的第一位字符)
        case 0x78: return 't'; // t
        case 0x3E: return 'U'; // U
        case 0x1C: return 'u'; // u
        case 0x6E: return 'y'; // y
        default: return ' ';
    }
}


// 异步远程小爱指令触发器
void triggerVirtualKey(uint8_t code, unsigned long duration_ms) {
    v_key_code = code; 
    v_trigger_time = millis() + duration_ms; 
    screen_off_time = millis() + 12000; // 收到小爱同学口令，屏幕立刻唤醒并维持一分钟
    Serial.printf("[IOT] 小爱同学远程指令触发键值: 0x%02X\n", code);
}

// ================= Core 0 低优先级后台任务：WiFi 维持与巴法云异步交互 =================
void iotTask(void *pvParameters) {
    Serial.println("[IOT] 智能硬件物联网任务已启动.");
    
    while (1) {
        // WiFi 连接监视器
        if (WiFi.status() != WL_CONNECTED) {
            Serial.println("[WIFI] 未连入局域网，等待重连...");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        // 巴法云服务器连接监视器 (非阻塞)
        if (!client.connected()) {
            Serial.println("[BEMFA] 正在尝试建立 TCP 云端连接...");
            if (client.connect(server_url, server_port)) {
                String req = "cmd=1&uid=" + accessKey + "&topic=" + topic1 + "\r\n";
                client.print(req);
                Serial.println("[BEMFA] 成功连接巴法云并成功订阅主题!");
                last_heartbeat_time = millis();
            } else {
                Serial.println("[BEMFA] TCP 连接建立失败，5秒后将再次尝试重连...");
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
        }

        // 心跳包维持 (45秒一次)
        if (millis() - last_heartbeat_time >= HEARTBEAT_INTERVAL) {
            client.print("ping\r\n"); 
            last_heartbeat_time = millis();
        }

        // 读取巴法云推送过来的控制指令
        while (client.available()) {
            char c = client.read();
            if (c == '\n') {
                if (iot_rx_buffer.indexOf("msg=") != -1) {
                    int msg_index = iot_rx_buffer.indexOf("msg=");
                    String msg = iot_rx_buffer.substring(msg_index + 4);
                    msg.trim();
                    
                    // 拦截处理小爱多档位格式 "on#1"
                    if (msg.indexOf("on#") != -1) {
                        int hash_pos = msg.indexOf('#');
                        int val = msg.substring(hash_pos + 1).toInt();                   
                        if (val == 1)      triggerVirtualKey(0x5F, 800);
                        else if (val == 2) triggerVirtualKey(0x6F, 800);
                        else if (val == 3) triggerVirtualKey(0x57, 800);
                        else if (val == 4) triggerVirtualKey(0x67, 800);
                    } 
                    else if (msg == "on" || msg == "1")  triggerVirtualKey(0x47, 1000); 
                    else if (msg == "off" || msg == "0") triggerVirtualKey(0x4F, 1000); 
                    else {
                        int val = msg.toInt();
                        if (val == 1)      triggerVirtualKey(0x5F, 800);
                        else if (val == 2) triggerVirtualKey(0x6F, 800);
                        else if (val == 3) triggerVirtualKey(0x57, 800);
                        else if (val == 4) triggerVirtualKey(0x67, 800);
                    }
                }
                iot_rx_buffer = ""; 
            } else if (c != '\r') {
                iot_rx_buffer += c; 
            }
        }

        // 释放运行权 50ms，防止任务长期占用 Core 0 的 CPU 造成软硬件看门狗复位
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== 智能高度控制器正常模式固件启动 ===");

    for (int i = 0; i < 6; i++) {
        pinMode(buttons[i].pin, INPUT_PULLUP);
    }

    // 1. 使用 ESP-IDF 确保 SDA 配置为开漏输入输出模式，并启用上拉
    gpio_config_t io_conf_sda = {};
    io_conf_sda.intr_type = GPIO_INTR_DISABLE;
    io_conf_sda.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    io_conf_sda.pin_bit_mask = (1ULL << SDA_IN);
    io_conf_sda.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf_sda.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io_conf_sda);

    // 2. 将 SCL 引脚配置为输入模式，并启用上拉
    gpio_config_t io_conf_scl = {};
    io_conf_scl.intr_type = GPIO_INTR_DISABLE;
    io_conf_scl.mode = GPIO_MODE_INPUT;
    io_conf_scl.pin_bit_mask = (1ULL << SCL_IN);
    io_conf_scl.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf_scl.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io_conf_scl);

    // 默认高电平释放 SDA 总线
    REG_WRITE(GPIO_OUT_W1TS_REG, (1 << SDA_IN));

    // 绑定全新安全引脚给硬件 I2C0，并设置 800kHz 超高速时钟以降低 OLED 刷新时对主线程的占用时间
    Wire.begin(OLED_SDA, OLED_SCL); 
    Wire.setClock(800000); 
    u8g2.begin();

    // 开机屏幕背光提示，10秒后自动关闭
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(25, 35, "SYSTEM ONLINE");
    u8g2.sendBuffer();

    Serial.printf("[WIFI] 正在连入局域网: %s ...\n", ssid);
    WiFi.begin(ssid, password);
    
    // 绑定 SDA 下降沿中断（代表 Master 发起 I2C Start 信号）
    attachInterrupt(SDA_IN, onSdaFallingInterrupt, FALLING);
    Serial.println("[SYSTEM] Core 0 中断服务函数绑定成功.");

    // 创建低优先级 WiFi/云端通信后台任务并绑定至 Core 0
    xTaskCreatePinnedToCore(
        iotTask, 
        "iotTask", 
        4096, 
        NULL, 
        2, 
        NULL, 
        0
    );
    Serial.println("[SYSTEM] Core 0 后台 IoT 网络状态机任务创建成功.");

    screen_off_time = millis() + 10000; // 开机提示保持10秒后自动转为黑屏待机
}

void loop() {
    unsigned long now = millis();
    uint8_t physical_active_code = 0x00;
    bool any_physical_pressed = false;

    // 1. 物理按键扫描与消抖 (每 10ms 扫描一次)
    for (int i = 0; i < 6; i++) {
        bool raw_reading = digitalRead(buttons[i].pin);
        if (raw_reading != buttons[i].last_raw_state) {
            buttons[i].last_debounce_time = now;
        }
        buttons[i].last_raw_state = raw_reading;
        if ((now - buttons[i].last_debounce_time) > DEBOUNCE_DELAY) {
            buttons[i].stable_state = raw_reading;
        }
        if (buttons[i].stable_state == LOW) { 
            physical_active_code = buttons[i].press_code; 
            any_physical_pressed = true; 
        }
    }

    if (any_physical_pressed) {
        screen_off_time = now + 12000; // 手指只要触碰任何按键，屏幕立刻唤醒并维持一分钟
        // 调试输出：当物理按键按下时，输出当前键信息
        static unsigned long last_btn_print = 0;
        if (now - last_btn_print > 300) {
            for (int i = 0; i < 6; i++) {
                if (buttons[i].stable_state == LOW) {
                    Serial.printf("[BUTTON] 检测到物理按键按下: %s, 键值: 0x%02X\n", buttons[i].name, buttons[i].press_code);
                }
            }
            last_btn_print = now;
        }
    }

    // 2. 决策按键总线流：网络虚拟按键享有极短期绝对优先抢占权，物理按键次之，无按键时输出 0x2E 开启防错保护
    current_key_code = (now < v_trigger_time) ? v_key_code : (any_physical_pressed ? physical_active_code : 0x2E);

    // 调试输出：监控主控 I2C 请求
    static unsigned long last_pin_check = 0;
    if (now - last_pin_check > 1000) {
        Serial.printf("[DEBUG] 引脚物理状态 -> SCL_IN (GPIO%d): %d, SDA_IN (GPIO%d): %d\n", 
                      SCL_IN, (REG_READ(GPIO_IN_REG) & (1 << SCL_IN)) != 0, 
                      SDA_IN, (REG_READ(GPIO_IN_REG) & (1 << SDA_IN)) != 0);
        last_pin_check = now;
    }

    static uint32_t last_isr_trigger_count = 0;
    if (isr_trigger_count != last_isr_trigger_count) {
        Serial.printf("[DEBUG] SDA 下降沿中断触发! 累计次数: %d\n", isr_trigger_count);
        last_isr_trigger_count = isr_trigger_count;
    }
    static uint32_t last_transaction_count = 0;
    if (transaction_count != last_transaction_count) {
        Serial.printf("[DEBUG] 检测到 I2C 地址字节: 0x%02X, 累计次数: %d\n", last_received_addr, transaction_count);
        last_transaction_count = transaction_count;
    }
    static uint32_t last_key_read_count = 0;
    if (key_read_count != last_key_read_count) {
        Serial.printf("[I2C] 主控读取按键, 次数: %d, 回应值: 0x%02X\n", key_read_count, current_key_code);
        last_key_read_count = key_read_count;
    }
    static uint32_t last_display_write_count = 0;
    if (display_write_count != last_display_write_count) {
        Serial.printf("[I2C] 主控写入显示, 次数: %d, 当前显存: [0x%02X, 0x%02X, 0x%02X, 0x%02X]\n", 
                      display_write_count, display_ram[0], display_ram[1], display_ram[2], display_ram[3]);
        last_display_write_count = display_write_count;
    }

    // 3. 屏幕电源硬件层省电状态机
    if (now < screen_off_time) {
        if (!is_screen_on) {
            u8g2.setPowerSave(0); // 唤醒物理屏幕像素扫描
            is_screen_on = true;
            Serial.println("[DISPLAY] 检测到动作，物理屏幕已唤醒点亮.");
        }
    } else {
        if (is_screen_on) {
            u8g2.setPowerSave(1); // 彻底切断背光与像素显示，进入无损全黑待机
            is_screen_on = false;
            Serial.println("[DISPLAY] 静置已满一分钟，屏幕转入节能黑屏模式.");
        }
    }

    // 4. 动态反解数据包并更新目标状态
    if (data_updated) { 
        data_updated = false;

        // 【防长亮增益过滤】：对比上一次的高度缓存，只有在高度数值发生真实变化时（代表桌子在动），才刷新屏幕关闭倒计时
        static uint8_t last_display_ram[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        bool height_changed = (display_ram[0] != last_display_ram[0] ||
                               display_ram[1] != last_display_ram[1] ||
                               display_ram[2] != last_display_ram[2] ||
                               display_ram[3] != last_display_ram[3]);
        if (height_changed) {
            screen_off_time = now + 12000; // 升降桌高度在变，屏幕不断自动续期 12 秒
            last_display_ram[0] = display_ram[0];
            last_display_ram[1] = display_ram[1];
            last_display_ram[2] = display_ram[2];
            last_display_ram[3] = display_ram[3];
        }

        char c1 = decodeSegment(display_ram[0]); 
        char c2 = decodeSegment(display_ram[1]); 
        char c3 = decodeSegment(display_ram[2]);
        char c4 = decodeSegment(display_ram[3]);
        
        // 统计有效非空字符个数
        int valid_char_count = 0;
        char chars[4] = {c1, c2, c3, c4};
        for (int i = 0; i < 4; i++) {
            if (chars[i] != ' ' && chars[i] != 0) {
                valid_char_count++;
            }
        }

        // 过滤干扰包（如 [0x00, 0x00, 0x00, 0xD7] 或字符不足的包）
        bool is_valid_packet = true;
        if (valid_char_count < 3 || 
            (display_ram[0] == 0x00 && display_ram[1] == 0x00 && display_ram[2] == 0x00 && display_ram[3] == 0xD7)) {
            is_valid_packet = false;
        }

        if (is_valid_packet) {
            bool is_numeric = true;
            char digits[5];
            int digit_idx = 0;
            for (int i = 0; i < 4; i++) {
                if (chars[i] >= '0' && chars[i] <= '9') {
                    digits[digit_idx++] = chars[i];
                } else if (chars[i] != ' ' && chars[i] != 0) {
                    is_numeric = false;
                }
            }
            digits[digit_idx] = '\0';

            if (is_numeric && digit_idx >= 3) {
                float target_val = 0.0f;
                if (digit_idx == 3) {
                    target_val = (digits[0] - '0') * 10.0f + (digits[1] - '0') + (digits[2] - '0') * 0.1f;
                } else if (digit_idx == 4) {
                    target_val = (digits[0] - '0') * 100.0f + (digits[1] - '0') * 10.0f + (digits[2] - '0') + (digits[3] - '0') * 0.1f;
                }
                
                target_height = target_val;
                is_target_numeric = true;
                if (!has_valid_height) {
                    current_display_height = target_val;
                    has_valid_height = true;
                }
            } else if (!is_numeric) {
                is_target_numeric = false;
                int write_idx = 0;
                for (int i = 0; i < 4; i++) {
                    if (chars[i] != ' ' && chars[i] != 0) {
                        current_non_numeric_str[write_idx++] = chars[i];
                    }
                }
                current_non_numeric_str[write_idx] = '\0';
                if (write_idx == 0) {
                    strcpy(current_non_numeric_str, "---");
                }
            }
        }
    }

    // 5. 30 FPS 定时平滑刷新屏幕
    static unsigned long last_screen_update = 0;
    if (now - last_screen_update >= 30) {
        last_screen_update = now;

        if (is_screen_on) {
            bool need_draw = false;
            char height_str[16] = "";

            if (is_target_numeric && has_valid_height) {
                float diff = target_height - current_display_height;
                if (fabs(diff) > 0.01f) {
                    if (fabs(diff) < 0.08f) {
                        current_display_height = target_height;
                    } else {
                        current_display_height += diff * 0.35f; // 平滑渐变系数
                    }
                    need_draw = true;
                }
                snprintf(height_str, sizeof(height_str), "%.1f", current_display_height);
            } else {
                // 非纯数字状态直接显示字符
                static char last_non_numeric[16] = "";
                if (strcmp(current_non_numeric_str, last_non_numeric) != 0) {
                    strcpy(last_non_numeric, current_non_numeric_str);
                    need_draw = true;
                }
                strcpy(height_str, current_non_numeric_str);
            }

            // 屏幕刚唤醒时强制重画一次
            static bool was_screen_on = false;
            if (is_screen_on && !was_screen_on) {
                need_draw = true;
            }
            was_screen_on = is_screen_on;

            if (need_draw && height_str[0] != '\0') {
                u8g2.clearBuffer();
                u8g2.setFont(u8g2_font_logisoso32_tf);
                int width = u8g2.getStrWidth(height_str);
                int x_pos = (128 - width) / 2;
                u8g2.drawStr(x_pos, 48, height_str);
                u8g2.sendBuffer();
            }
        }
    }

    delay(10); 
}