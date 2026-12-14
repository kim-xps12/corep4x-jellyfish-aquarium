/*
 * CoreP4X ボード初期化: 内部 I2C、IO エキスパンダ M5IOE1、PMIC M5PM1、LCD 電源とリセット、バックライト
 *
 * M5IOE1 のレジスタ定義は m5stack/M5IOE1 (MIT) の M5IOE1.h による。
 * 16 bit レジスタは下位バイトが先 (reg = L, reg+1 = H)。ピン番号は 0 始まり (PIN_1 = 0)。
 */
#include "corep4x_board.h"

#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "corep4x";

/* 内部 I2C (m5_corep4_pinmap.h) */
#define I2C_PORT        I2C_NUM_0
#define I2C_SCL         9
#define I2C_SDA         11
#define I2C_DEV_HZ      100000 /* M5IOE1 と M5PM1 の出荷時の速度。400 kHz 化は各デバイスの設定が要る */

#define ADDR_M5IOE1     0x4F /* 工場出荷ファームの起動ログで確認 */
#define ADDR_M5PM1      0x6E

/* M5IOE1 レジスタ */
#define IOE_REG_UID_L      0x00
#define IOE_REG_REV        0x02
#define IOE_REG_GPIO_MODE  0x03 /* 1 = output */
#define IOE_REG_GPIO_OUT   0x05
#define IOE_REG_GPIO_DRV   0x13 /* 1 = open-drain */
#define IOE_REG_PWM1_DUTY  0x1B /* L: duty[7:0], H: [7]EN [6]POL [3:0]duty[11:8] */
#define IOE_REG_PWM_FREQ   0x25
#define IOE_PWM_EN         (1 << 7)
#define IOE_IO_DELAY_US    500 /* M5IOE1 ライブラリと同じ転送間隔 */

/* M5IOE1 のピン (0 始まり) */
#define IOE_TP_RST      7  /* PIN_8  */
#define IOE_LCD_BL      8  /* PIN_9  (PWM1) */
#define IOE_LCD_PWR_EN  9  /* PIN_10 */
#define IOE_LCD_RST     10 /* PIN_11 */
#define IOE_L3B_EN      11 /* PIN_12 周辺機器の 3.3 V 系統 */

/* M5PM1 レジスタ */
#define PM1_REG_WDT_CNT 0x0A /* 0 = ウォッチドッグ無効 */

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_ioe;
static i2c_master_dev_handle_t s_pm1;

i2c_master_bus_handle_t corep4x_i2c_bus(void)
{
    return s_bus;
}

static esp_err_t dev_write(i2c_master_dev_handle_t dev, const uint8_t *buf, size_t len)
{
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {
        err = i2c_master_transmit(dev, buf, len, 50);
        esp_rom_delay_us(IOE_IO_DELAY_US);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    return err;
}

static esp_err_t dev_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *buf, size_t len)
{
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {
        err = i2c_master_transmit_receive(dev, &reg, 1, buf, len, 50);
        esp_rom_delay_us(IOE_IO_DELAY_US);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    return err;
}

static esp_err_t ioe_read16(uint8_t reg, uint16_t *val)
{
    uint8_t b[2];
    ESP_RETURN_ON_ERROR(dev_read(s_ioe, reg, b, 2), TAG, "ioe read 0x%02x", reg);
    *val = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
    return ESP_OK;
}

static esp_err_t ioe_write16(uint8_t reg, uint16_t val)
{
    uint8_t b[3] = {reg, (uint8_t)(val & 0xFF), (uint8_t)(val >> 8)};
    return dev_write(s_ioe, b, 3);
}

static esp_err_t ioe_update16(uint8_t reg, uint16_t mask, uint16_t bits)
{
    uint16_t v;
    ESP_RETURN_ON_ERROR(ioe_read16(reg, &v), TAG, "rmw read");
    v = (v & ~mask) | (bits & mask);
    return ioe_write16(reg, v);
}

/* 出力に設定する。レベルを先に書いてからモードを切り替え、切替時の瞬間的な誤レベルを避ける */
static esp_err_t ioe_output(int pin, bool level, bool open_drain)
{
    const uint16_t m = 1u << pin;
    ESP_RETURN_ON_ERROR(ioe_update16(IOE_REG_GPIO_OUT, m, level ? m : 0), TAG, "out");
    ESP_RETURN_ON_ERROR(ioe_update16(IOE_REG_GPIO_DRV, m, open_drain ? m : 0), TAG, "drv");
    ESP_RETURN_ON_ERROR(ioe_update16(IOE_REG_GPIO_MODE, m, m), TAG, "mode");
    return ESP_OK;
}

static esp_err_t ioe_set(int pin, bool level)
{
    const uint16_t m = 1u << pin;
    return ioe_update16(IOE_REG_GPIO_OUT, m, level ? m : 0);
}

esp_err_t corep4x_backlight_set(uint8_t percent)
{
    if (percent > 100) {
        percent = 100;
    }
    /* 工場出荷ファームと同じ 50 kHz。PWM1 は IO9 (LCD_BL) に固定で割り当てられている */
    uint8_t f[3] = {IOE_REG_PWM_FREQ, 50000 & 0xFF, 50000 >> 8};
    ESP_RETURN_ON_ERROR(dev_write(s_ioe, f, 3), TAG, "pwm freq");
    uint16_t duty12 = (uint16_t)(percent * 0x0FFF / 100);
    uint8_t d[3] = {IOE_REG_PWM1_DUTY, (uint8_t)(duty12 & 0xFF),
                    (uint8_t)(((duty12 >> 8) & 0x0F) | (percent ? IOE_PWM_EN : 0))};
    ESP_RETURN_ON_ERROR(dev_write(s_ioe, d, 3), TAG, "pwm duty");
    /* 押し出し (push-pull) 出力にする */
    return ioe_update16(IOE_REG_GPIO_DRV, 1u << IOE_LCD_BL, 0);
}

esp_err_t corep4x_board_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "i2c bus");

    /* 診断用: バス上の全デバイスを表示 */
    char line[128];
    int n = 0;
    for (int a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(s_bus, a, 20) == ESP_OK) {
            n += snprintf(line + n, sizeof(line) - n, " %02X", a);
        }
    }
    ESP_LOGI(TAG, "I2C devices:%s", n ? line : " (none)");

    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = I2C_DEV_HZ};
    dc.device_address = ADDR_M5IOE1;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dc, &s_ioe), TAG, "add ioe");
    dc.device_address = ADDR_M5PM1;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dc, &s_pm1), TAG, "add pm1");

    uint8_t id[3] = {0};
    ESP_RETURN_ON_ERROR(dev_read(s_ioe, IOE_REG_UID_L, id, 3), TAG, "M5IOE1 not responding at 0x%02X", ADDR_M5IOE1);
    ESP_LOGI(TAG, "M5IOE1 UID=0x%02X%02X FW=0x%02X", id[1], id[0], id[2]);

    /* PMIC のウォッチドッグを無効にする (工場出荷ファームと同じ)。失敗しても表示には影響しないので続行 */
    uint8_t wdt[2] = {PM1_REG_WDT_CNT, 0};
    if (dev_write(s_pm1, wdt, 2) != ESP_OK) {
        ESP_LOGW(TAG, "M5PM1 watchdog disable failed");
    }

    /* リセット線はオープンドレインで解放 (High) にしておく */
    ESP_RETURN_ON_ERROR(ioe_output(IOE_TP_RST, true, true), TAG, "tp rst");
    ESP_RETURN_ON_ERROR(ioe_output(IOE_LCD_RST, true, true), TAG, "lcd rst");
    /* 周辺 3.3 V 系統と LCD 電源 */
    ESP_RETURN_ON_ERROR(ioe_output(IOE_L3B_EN, true, false), TAG, "l3b");
    ESP_RETURN_ON_ERROR(ioe_output(IOE_LCD_PWR_EN, true, false), TAG, "lcd pwr");
    vTaskDelay(pdMS_TO_TICKS(50));

    /* LCD リセット: 工場出荷ファームと同じ 100 ms Low、解放後 120 ms 待つ */
    ESP_RETURN_ON_ERROR(ioe_set(IOE_LCD_RST, false), TAG, "rst low");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(ioe_set(IOE_LCD_RST, true), TAG, "rst high");
    vTaskDelay(pdMS_TO_TICKS(120));

    /* 初期化中の表示の乱れを見せないため、バックライトは表示の初期化後に点ける */
    return corep4x_backlight_set(0);
}

esp_err_t corep4x_touch_reset(void)
{
    ESP_RETURN_ON_ERROR(ioe_set(IOE_TP_RST, false), TAG, "touch reset");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(ioe_set(IOE_TP_RST, true), TAG, "touch release");
    vTaskDelay(pdMS_TO_TICKS(120));
    return ESP_OK;
}

// M5PM1 VBAT_L / VBAT_H（mV）。充電設定には書き込まない。
esp_err_t corep4x_battery_mv(uint16_t *mv)
{
    uint8_t value[2];
    esp_err_t err = dev_read(s_pm1, 0x22, value, sizeof(value));
    if (err != ESP_OK) return err;
    *mv = value[0] | ((uint16_t)value[1] << 8);
    return ESP_OK;
}
