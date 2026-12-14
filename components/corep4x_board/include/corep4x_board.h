/*
 * M5Stack CoreP4X ボード初期化と、ダブルバッファの表示ドライバ
 *
 * 値の出典: M5CoreP4X-UserDemo (commit 2bd4c44) の m5_corep4_pinmap.h / m5_corep4_component.h、
 *           および工場出荷ファームウェアの起動ログ (M5IOE1 = 0x4F, M5PM1 = 0x6E)。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_types.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COREP4X_LCD_W 480
#define COREP4X_LCD_H 480
#define COREP4X_FB_BYTES (COREP4X_LCD_W * COREP4X_LCD_H * 2) /* RGB565 */

/* I2C バス、IO エキスパンダ (M5IOE1)、PMIC (M5PM1) の初期化と、LCD 電源の投入・リセット */
esp_err_t corep4x_board_init(void);
esp_err_t corep4x_touch_reset(void);
esp_err_t corep4x_battery_mv(uint16_t *mv);
i2c_master_bus_handle_t corep4x_i2c_bus(void);

/* バックライト 0..100 % (M5IOE1 の PWM1 = IO9) */
esp_err_t corep4x_backlight_set(uint8_t percent);

/* MIPI-DSI (2 lane) + ST7102 の初期化。フレームバッファ 2 面を PSRAM に確保する */
esp_err_t corep4x_display_init(void);
esp_err_t corep4x_display_init_buffers(int count);
/* 3 面のときだけ、次回の背景を先に転送できる面を返す。 */
uint16_t *corep4x_display_spare(void);

esp_lcd_panel_handle_t corep4x_display_panel(void);

/* 次に描く面 (表示されていない面) */
uint16_t *corep4x_display_back(void);
/* いま表示されている面 */
uint16_t *corep4x_display_front(void);

/*
 * 裏の面を表示に切り替える。
 * - writeback_bytes: 裏の面の先頭から何バイトをキャッシュからメモリへ書き戻すか。
 *   CPU で全面を描いたなら COREP4X_FB_BYTES、PPA など DMA だけで描いたなら 0。
 * - 戻るのは、それまで表示していた面の送出が終わり、その面に描いてよくなった時点。
 *   したがって描画がリフレッシュ周期より短ければ、フレームレートはパネルのリフレッシュレートに揃う。
 * - corep4x_display_init() を呼んだのと同じコアから呼ぶこと (割り込みとの競合を避けるため)。
 */
void corep4x_display_present(size_t writeback_bytes);

/* 送出を終えたフレームの累計数 (DMA のフレーム完了割り込みの回数) */
uint32_t corep4x_display_frames_scanned(void);
/* タイミング設定から計算したリフレッシュレート [Hz] */
float corep4x_display_nominal_hz(void);
/* present() が割り込みとの重なりを検出して 1 フレーム余分に待った回数 */
uint32_t corep4x_display_extra_waits(void);

#ifdef __cplusplus
}
#endif
