/*
 * CoreP4X 表示: MIPI-DSI 2 lane + ST7102 (480x480 RGB565)、フレームバッファ 2 面または 3 面の切替
 *
 * タイミングと電源の値は M5CoreP4X-UserDemo の m5_corep4_component.h と同じ。
 *
 * 切替の仕組み (ESP-IDF v5.5 の esp_lcd_panel_dpi.c):
 *   DMA はフレームの送出を終えるたびに割り込みを出し、その割り込みの中で cur_fb_index の面から次の送出を始める。
 *   esp_lcd_panel_draw_bitmap() にフレームバッファ自身のポインタを渡すと、コピーせずに cur_fb_index だけを書き換える。
 *   よって「裏の面を指定 → 次のフレーム完了割り込み」で裏の面の送出が始まり、それまでの表の面が空く。
 */
#include "corep4x_board.h"

#include <string.h>
#include "esp_cache.h"
#include "esp_check.h"
#include "esp_attr.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st7102.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "corep4x_disp";

#define DSI_LANES        2
#define DSI_LANE_MBPS    700
#define DPI_CLK_MHZ      24
#define T_HSYNC          2
#define T_HBP            40
#define T_HFP            40
#define T_VSYNC          4
#define T_VBP            8
#define T_VFP            200
#define DPHY_LDO_CHAN    3    /* 回路図の ESP_LDO3 */
#define DPHY_LDO_MV      2500

static esp_ldo_channel_handle_t s_ldo;
static esp_lcd_dsi_bus_handle_t s_dsi;
static esp_lcd_panel_io_handle_t s_dbi;
static esp_lcd_panel_handle_t s_panel;
static uint16_t *s_fb[3];
static int s_count;
static int s_back = 1; /* 初期状態では面 0 が送出されている */
static int s_core = -1;
static volatile uint32_t s_frames;
static TaskHandle_t volatile s_waiter;
static uint32_t s_extra_waits;

static IRAM_ATTR bool on_frame_done(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata, void *ctx)
{
    s_frames++;
    BaseType_t hp = pdFALSE;
    TaskHandle_t w = s_waiter;
    if (w) {
        vTaskNotifyGiveFromISR(w, &hp);
    }
    return hp == pdTRUE;
}

esp_err_t corep4x_display_init(void)
{
    return corep4x_display_init_buffers(2);
}

esp_err_t corep4x_display_init_buffers(int count)
{
    if (count!=2 && count!=3) return ESP_ERR_INVALID_ARG;
    s_count=count;
    esp_ldo_channel_config_t ldo_cfg = {.chan_id = DPHY_LDO_CHAN, .voltage_mv = DPHY_LDO_MV};
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &s_ldo), TAG, "ldo");

    esp_lcd_dsi_bus_config_t bus_cfg = {
        .bus_id = 0,
        .num_data_lanes = DSI_LANES,
        /* phy_clk_src は 0 のままにする。ドライバがチップの版に合う既定値 (rev3 では XTAL) を選ぶ。
           MIPI_DSI_PHY_CLK_SRC_DEFAULT は rev3 未満向けの値で、rev3 では abort する */
        .lane_bit_rate_mbps = DSI_LANE_MBPS,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_dsi_bus(&bus_cfg, &s_dsi), TAG, "dsi bus");

    esp_lcd_dbi_io_config_t dbi_cfg = {.virtual_channel = 0, .lcd_cmd_bits = 8, .lcd_param_bits = 8};
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_dbi(s_dsi, &dbi_cfg, &s_dbi), TAG, "dbi io");

    esp_lcd_dpi_panel_config_t dpi_cfg = {
        .virtual_channel = 0,
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = DPI_CLK_MHZ,
        .in_color_format = LCD_COLOR_FMT_RGB565,
        .out_color_format = LCD_COLOR_FMT_RGB565,
        .num_fbs = count,
        .video_timing = {
            .h_size = COREP4X_LCD_W,
            .v_size = COREP4X_LCD_H,
            .hsync_pulse_width = T_HSYNC,
            .hsync_back_porch = T_HBP,
            .hsync_front_porch = T_HFP,
            .vsync_pulse_width = T_VSYNC,
            .vsync_back_porch = T_VBP,
            .vsync_front_porch = T_VFP,
        },
    };
    st7102_vendor_config_t vendor = {
        .init_cmds = st7102_init_cmds,
        .init_cmds_size = sizeof(st7102_init_cmds) / sizeof(st7102_init_cmds[0]),
        .init_in_command_mode = false,
        .mipi_config = {.dsi_bus = s_dsi, .dpi_config = &dpi_cfg},
    };
    esp_lcd_panel_dev_config_t dev_cfg = {
        .reset_gpio_num = -1, /* リセットは IO エキスパンダ経由で corep4x_board_init() が行う */
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7102(s_dbi, &dev_cfg, &s_panel), TAG, "st7102");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "disp on");

    void *fb0 = NULL, *fb1 = NULL, *fb2 = NULL;
    ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_get_frame_buffer(s_panel, count, &fb0, &fb1, &fb2), TAG, "get fb");
    s_fb[0] = fb0;
    s_fb[1] = fb1;
    s_fb[2] = fb2;
    for (int i = 0; i < count; i++) {
        memset(s_fb[i], 0, COREP4X_FB_BYTES);
        esp_cache_msync(s_fb[i], COREP4X_FB_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    }

    esp_lcd_dpi_panel_event_callbacks_t cbs = {
        .on_frame_buf_complete = on_frame_done,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_register_event_callbacks(s_panel, &cbs, NULL), TAG, "cbs");

    s_core = xPortGetCoreID();
    ESP_LOGI(TAG, "fb0=%p fb1=%p, nominal %.2f Hz, core %d", s_fb[0], s_fb[1], corep4x_display_nominal_hz(), s_core);
    return ESP_OK;
}

esp_lcd_panel_handle_t corep4x_display_panel(void)
{
    return s_panel;
}

uint16_t *corep4x_display_back(void)
{
    return s_fb[s_back];
}

uint16_t *corep4x_display_front(void)
{
    return s_fb[(s_back+s_count-1)%s_count];
}

uint16_t *corep4x_display_spare(void)
{
    return s_count==3 ? s_fb[(s_back+1)%3] : NULL;
}

uint32_t corep4x_display_frames_scanned(void)
{
    return s_frames;
}

uint32_t corep4x_display_extra_waits(void)
{
    return s_extra_waits;
}

float corep4x_display_nominal_hz(void)
{
    const float htotal = COREP4X_LCD_W + T_HSYNC + T_HBP + T_HFP;
    const float vtotal = COREP4X_LCD_H + T_VSYNC + T_VBP + T_VFP;
    return DPI_CLK_MHZ * 1e6f / (htotal * vtotal);
}

void corep4x_display_present(size_t writeback_bytes)
{
    /*
     * フレーム完了割り込みはこのコアで動くので、このタスクの命令の間に割り込みが入るときは割り込み全体が先に終わる。
     * draw_bitmap() の前後で s_frames が変わっていなければ、次の割り込みは必ず新しい cur_fb_index を読む。
     * 変わっていた場合、割り込みが cur_fb_index の書換えの前か後かは区別できないので、どちらでも正しい
     * 「次の割り込み」まで待つ (書換えの後だったときは 1 フレーム余分に待つことになる)。
     */
    configASSERT(xPortGetCoreID() == s_core);
    uint16_t *back = s_fb[s_back];
    if (writeback_bytes) {
        if (writeback_bytes > COREP4X_FB_BYTES) {
            writeback_bytes = COREP4X_FB_BYTES;
        }
        esp_cache_msync(back, writeback_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    }
    s_waiter = xTaskGetCurrentTaskHandle();
    const uint32_t before = s_frames;
    /* 1 行だけを指定して、ドライバ内のキャッシュ書き戻しを最小にする (全体は上で書き戻し済み) */
    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, COREP4X_LCD_W, 1, back);
    const uint32_t after = s_frames;
    if (after != before) {
        s_extra_waits++;
    }
    const uint32_t target = after + 1;
    TickType_t t0 = xTaskGetTickCount();
    while ((int32_t)(s_frames - target) < 0) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (xTaskGetTickCount() - t0 > pdMS_TO_TICKS(500)) {
            ESP_LOGE(TAG, "no frame-done interrupt for 500 ms");
            break;
        }
    }
    s_waiter = NULL;
    s_back = (s_back+1)%s_count;
}
