/*
 * CoreP4X 高速描画: 計測と、2 コアで全画素を毎フレーム描くデモ
 *
 * 1. 起動直後に計測し、結果をシリアルと画面に出す
 *    - パネルのリフレッシュレート (フレーム完了割り込みの数から実測)
 *    - CPU による全画面の塗り (1 コア / 2 コア)、キャッシュの書き戻し、memcpy
 *    - 全画素を計算する描画 (1 コア / 2 コア)
 *    - PPA: 塗りつぶし、2 倍拡大、90 度回転、アルファ合成 (いずれも 480x480)
 * 2. その後は、全画素を 2 コアで毎フレーム計算して表示し、FPS と処理時間を画面とシリアルに出す
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "corep4x_board.h"
#include "driver/ppa.h"
#include "esp_async_memcpy.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "font5x7.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define W COREP4X_LCD_W
#define H COREP4X_LCD_H
#define FB_BYTES COREP4X_FB_BYTES

static const char *TAG = "fastdraw";

static inline int64_t now_us(void)
{
    return esp_timer_get_time();
}

static inline uint16_t rgb565(int r, int g, int b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

/* ------------------------------------------------------------------ */
/* 描き方は 2 通り
 *  DIRECT: PSRAM のフレームバッファへ CPU が直接書く (キャッシュ経由)
 *  STRIP : 内部 SRAM の帯 (STRIP_H 行) に書き、DMA (AXI-GDMA) でフレームバッファへ送る。
 *          コアごとに帯を 2 面持ち、片方を DMA で送っている間にもう片方へ描く */

/* dst は行 y0 の先頭。行 y0..y1-1 を dst から W 画素ずつ詰めて書く */
typedef void (*rows_fn_t)(uint16_t *dst, int y0, int y1, const void *arg);

#define STRIP_H 16
#define STRIP_BYTES (W * STRIP_H * 2)

typedef struct {
    async_memcpy_handle_t mcp;
    uint16_t *buf[2];
    SemaphoreHandle_t free_sem[2]; /* DMA が送り終えたら Give */
} strip_ctx_t;
static strip_ctx_t s_strip[2]; /* コア 0 用、コア 1 用 */

static IRAM_ATTR bool strip_dma_done(async_memcpy_handle_t h, async_memcpy_event_t *e, void *arg)
{
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)arg, &hp);
    return hp == pdTRUE;
}

static void strip_init(void)
{
    for (int c = 0; c < 2; c++) {
        async_memcpy_config_t cfg = ASYNC_MEMCPY_DEFAULT_CONFIG();
        cfg.dma_burst_size = 64;
        ESP_ERROR_CHECK(esp_async_memcpy_install_gdma_axi(&cfg, &s_strip[c].mcp));
        for (int i = 0; i < 2; i++) {
            s_strip[c].buf[i] = heap_caps_aligned_alloc(64, STRIP_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
            assert(s_strip[c].buf[i]);
            s_strip[c].free_sem[i] = xSemaphoreCreateBinary();
            xSemaphoreGive(s_strip[c].free_sem[i]);
        }
    }
}

static void strip_rows(rows_fn_t fn, uint16_t *fb, int y0, int y1, const void *arg, int core)
{
    strip_ctx_t *st = &s_strip[core];
    int i = 0;
    for (int y = y0; y < y1; y += STRIP_H, i ^= 1) {
        const int h = (y1 - y < STRIP_H) ? (y1 - y) : STRIP_H;
        xSemaphoreTake(st->free_sem[i], portMAX_DELAY);
        fn(st->buf[i], y, y + h, arg);
        ESP_ERROR_CHECK(esp_async_memcpy(st->mcp, fb + y * W, st->buf[i], h * W * 2, strip_dma_done, st->free_sem[i]));
    }
    for (int k = 0; k < 2; k++) { /* 2 面とも送り終わるまで待つ */
        xSemaphoreTake(st->free_sem[k], portMAX_DELAY);
        xSemaphoreGive(st->free_sem[k]);
    }
}

static void do_rows(rows_fn_t fn, uint16_t *fb, int y0, int y1, const void *arg, bool strip, int core)
{
    if (strip) {
        strip_rows(fn, fb, y0, y1, arg, core);
    } else {
        fn(fb + y0 * W, y0, y1, arg);
    }
}

/* 2 コアで行を分担する: コア 0 (呼び出し側) が上半分、コア 1 の worker が下半分 */
static struct {
    rows_fn_t fn;
    uint16_t *fb;
    int y0, y1;
    const void *arg;
    bool strip;
} s_job;
static SemaphoreHandle_t s_go, s_done;

static void worker_task(void *unused)
{
    for (;;) {
        xSemaphoreTake(s_go, portMAX_DELAY);
        do_rows(s_job.fn, s_job.fb, s_job.y0, s_job.y1, s_job.arg, s_job.strip, 1);
        xSemaphoreGive(s_done);
    }
}

static void run_rows(rows_fn_t fn, uint16_t *fb, const void *arg, bool dual, bool strip)
{
    if (!dual) {
        do_rows(fn, fb, 0, H, arg, strip, 0);
        return;
    }
    s_job.fn = fn;
    s_job.fb = fb;
    s_job.y0 = H / 2;
    s_job.y1 = H;
    s_job.arg = arg;
    s_job.strip = strip;
    xSemaphoreGive(s_go);
    do_rows(fn, fb, 0, H / 2, arg, strip, 0);
    xSemaphoreTake(s_done, portMAX_DELAY);
}

/* ------------------------------------------------------------------ */
/* 描画の部品 */

static void fill_rows(uint16_t *dst, int y0, int y1, const void *arg)
{
    const uint32_t c = *(const uint32_t *)arg;
    uint32_t *p = (uint32_t *)dst;
    uint32_t *e = (uint32_t *)(dst + (y1 - y0) * W);
    while (p < e) { /* 1 行 960 B = 32 B x 30 */
        p[0] = c; p[1] = c; p[2] = c; p[3] = c;
        p[4] = c; p[5] = c; p[6] = c; p[7] = c;
        p += 8;
    }
}

static void rect(uint16_t *fb, int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++) {
        uint16_t *p = fb + j * W + x;
        for (int i = 0; i < w; i++) {
            p[i] = c;
        }
    }
}

/* 5x7 の文字を scale 倍で描く。文字送りは 6*scale */
static void text(uint16_t *fb, int x, int y, int scale, uint16_t fg, const char *s)
{
    for (; *s; s++, x += 6 * scale) {
        int ch = (unsigned char)*s;
        if (ch >= 'a' && ch <= 'z') {
            ch -= 32;
        }
        if (ch < 0x20 || ch > 0x5A) {
            ch = ' ';
        }
        const uint8_t *g = FONT5X7[ch - 0x20];
        for (int cx = 0; cx < 5; cx++) {
            for (int cy = 0; cy < 7; cy++) {
                if (g[cx] & (1 << cy)) {
                    rect(fb, x + cx * scale, y + cy * scale, scale, scale, fg);
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* 全画素を計算する描画 (4 つの正弦波の和を色に変換)。表は毎フレーム作り直す */

static uint8_t s_sin[256]; /* 0..255 */

typedef struct {
    uint8_t cx[W];     /* 列ごとの項 */
    uint8_t ry[H];     /* 行ごとの項 (色の回転を含む) */
    uint8_t dg[W + H]; /* 斜め方向の項 */
    uint8_t zr[256];   /* 中心からの距離の 2 乗に対する項 */
    int zx, zy;        /* 同心円の中心 */
    uint16_t pal[256]; /* RGB565 */
} wave_t;

static void wave_setup(wave_t *p, uint32_t f)
{
    for (int x = 0; x < W; x++) {
        p->cx[x] = s_sin[(x + f * 2) & 255] >> 2;
    }
    for (int y = 0; y < H; y++) {
        p->ry[y] = (uint8_t)((s_sin[(y * 2 - f * 3) & 255] >> 2) + f);
    }
    for (int k = 0; k < W + H; k++) {
        p->dg[k] = s_sin[((k * 3) / 2 + f) & 255] >> 2;
    }
    for (int i = 0; i < 256; i++) {
        p->zr[i] = s_sin[(i * 4) & 255] >> 2;
    }
    p->zx = W / 2 + (int)(160.0f * sinf(f * 0.013f));
    p->zy = H / 2 + (int)(160.0f * cosf(f * 0.017f));
}

static void wave_rows(uint16_t *dst, int y0, int y1, const void *arg)
{
    const wave_t *p = arg;
    for (int y = y0; y < y1; y++) {
        uint32_t *row = (uint32_t *)(dst + (y - y0) * W);
        const uint8_t ry = p->ry[y];
        const uint8_t *dg = p->dg + y;
        const int dy = y - p->zy;
        int dx = -p->zx;
        uint32_t r2 = (uint32_t)(dx * dx + dy * dy);
        for (int x = 0; x < W; x += 2) {
            uint8_t v0 = p->cx[x] + ry + dg[x] + p->zr[(r2 >> 8) & 255];
            r2 += 2 * dx + 1;
            dx++;
            uint8_t v1 = p->cx[x + 1] + ry + dg[x + 1] + p->zr[(r2 >> 8) & 255];
            r2 += 2 * dx + 1;
            dx++;
            row[x >> 1] = p->pal[v0] | ((uint32_t)p->pal[v1] << 16);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 計測 */

typedef struct {
    float refresh_hz;
    float fill1_ms, fill2_ms, wb_ms, memcpy_ms;
    float wave1_ms, wave2_ms;
    float sfill2_ms, wave_cpu_ms, swave1_ms, swave2_ms; /* STRIP: SRAM に描いて DMA で送る */
    float ppa_fill_ms, ppa_scale_ms, ppa_rot_ms, ppa_blend_ms;
} bench_t;

#define MBPS(bytes, ms) ((bytes) / 1048576.0f / ((ms) / 1000.0f))

static float time_rows(rows_fn_t fn, const void *arg, bool dual, bool strip, int n)
{
    uint16_t *fb = corep4x_display_back();
    int64_t t0 = now_us();
    for (int i = 0; i < n; i++) {
        run_rows(fn, fb, arg, dual, strip);
    }
    return (now_us() - t0) / 1000.0f / n;
}

/* 計算だけの時間: 1 コアで全行を SRAM の帯に描き、送らない */
static float time_compute_only(rows_fn_t fn, const void *arg, int n)
{
    uint16_t *buf = s_strip[0].buf[0];
    int64_t t0 = now_us();
    for (int i = 0; i < n; i++) {
        for (int y = 0; y < H; y += STRIP_H) {
            fn(buf, y, y + STRIP_H, arg);
        }
    }
    return (now_us() - t0) / 1000.0f / n;
}

static esp_err_t run_bench(bench_t *b, wave_t *wv)
{
    const int N = 20;
    uint16_t *back = corep4x_display_back();
    uint16_t *front = corep4x_display_front();

    /* リフレッシュレート: 2 秒間のフレーム完了割り込みの数 */
    uint32_t f0 = corep4x_display_frames_scanned();
    int64_t t0 = now_us();
    vTaskDelay(pdMS_TO_TICKS(2000));
    uint32_t f1 = corep4x_display_frames_scanned();
    b->refresh_hz = (f1 - f0) * 1e6f / (now_us() - t0);

    uint32_t c = 0x18C318C3;
    b->fill1_ms = time_rows(fill_rows, &c, false, false, N);
    b->fill2_ms = time_rows(fill_rows, &c, true, false, N);
    b->sfill2_ms = time_rows(fill_rows, &c, true, true, N);

    /* 書き戻し: 全面を汚してから測る */
    float wb = 0;
    for (int i = 0; i < N; i++) {
        run_rows(fill_rows, back, &c, true, false);
        int64_t t = now_us();
        esp_cache_msync(back, FB_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
        wb += (now_us() - t);
    }
    b->wb_ms = wb / 1000.0f / N;

    t0 = now_us();
    for (int i = 0; i < N; i++) {
        memcpy(back, front, FB_BYTES);
    }
    b->memcpy_ms = (now_us() - t0) / 1000.0f / N;

    wave_setup(wv, 0);
    b->wave1_ms = time_rows(wave_rows, wv, false, false, N);
    b->wave2_ms = time_rows(wave_rows, wv, true, false, N);
    b->wave_cpu_ms = time_compute_only(wave_rows, wv, N);
    b->swave1_ms = time_rows(wave_rows, wv, false, true, N);
    b->swave2_ms = time_rows(wave_rows, wv, true, true, N);
    esp_cache_msync(back, FB_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);

    /* PPA */
    ppa_client_handle_t srm, blend, fill;
    ppa_client_config_t pc = {.oper_type = PPA_OPERATION_SRM, .max_pending_trans_num = 1};
    ESP_RETURN_ON_ERROR(ppa_register_client(&pc, &srm), TAG, "ppa srm");
    pc.oper_type = PPA_OPERATION_BLEND;
    ESP_RETURN_ON_ERROR(ppa_register_client(&pc, &blend), TAG, "ppa blend");
    pc.oper_type = PPA_OPERATION_FILL;
    ESP_RETURN_ON_ERROR(ppa_register_client(&pc, &fill), TAG, "ppa fill");

    const ppa_out_pic_blk_config_t out565 = {
        .buffer = back, .buffer_size = FB_BYTES, .pic_w = W, .pic_h = H, .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
    };

    ppa_fill_oper_config_t fc = {
        .out = out565, .fill_block_w = W, .fill_block_h = H,
        .fill_argb_color = {.val = 0xFF204060}, .mode = PPA_TRANS_MODE_BLOCKING,
    };
    fc.out.fill_cm = PPA_FILL_COLOR_MODE_RGB565;
    t0 = now_us();
    for (int i = 0; i < N; i++) {
        ESP_RETURN_ON_ERROR(ppa_do_fill(fill, &fc), TAG, "fill");
    }
    b->ppa_fill_ms = (now_us() - t0) / 1000.0f / N;

    /* 2 倍拡大: 240x240 RGB565 -> 480x480 */
    const int SW = 240, SH = 240;
    uint16_t *src = heap_caps_aligned_calloc(128, 1, SW * SH * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    /* 合成用の前景: 480x480 ARGB8888、左から右へ不透明度が増える */
    uint32_t *fg = heap_caps_aligned_calloc(128, 1, W * H * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    ESP_RETURN_ON_FALSE(src && fg, ESP_ERR_NO_MEM, TAG, "bench buffers");
    for (int y = 0; y < SH; y++) {
        for (int x = 0; x < SW; x++) {
            src[y * SW + x] = ((x ^ y) & 16) ? 0xFFFF : rgb565(x, y, 128);
        }
    }
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            fg[y * W + x] = ((uint32_t)(x * 255 / W) << 24) | 0x00FF8000;
        }
    }

    ppa_srm_oper_config_t sc = {
        .in = {.buffer = src, .pic_w = SW, .pic_h = SH, .block_w = SW, .block_h = SH, .srm_cm = PPA_SRM_COLOR_MODE_RGB565},
        .out = out565,
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
        .scale_x = 2.0f, .scale_y = 2.0f,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    t0 = now_us();
    for (int i = 0; i < N; i++) {
        ESP_RETURN_ON_ERROR(ppa_do_scale_rotate_mirror(srm, &sc), TAG, "scale");
    }
    b->ppa_scale_ms = (now_us() - t0) / 1000.0f / N;

    /* 90 度回転: 表の面 480x480 -> 裏の面 */
    sc.in = (ppa_in_pic_blk_config_t){.buffer = front, .pic_w = W, .pic_h = H, .block_w = W, .block_h = H,
                                      .srm_cm = PPA_SRM_COLOR_MODE_RGB565};
    sc.rotation_angle = PPA_SRM_ROTATION_ANGLE_90;
    sc.scale_x = sc.scale_y = 1.0f;
    t0 = now_us();
    for (int i = 0; i < N; i++) {
        ESP_RETURN_ON_ERROR(ppa_do_scale_rotate_mirror(srm, &sc), TAG, "rotate");
    }
    b->ppa_rot_ms = (now_us() - t0) / 1000.0f / N;

    /* アルファ合成: 背景 = 表の面 (RGB565)、前景 = ARGB8888 -> 裏の面 (RGB565) */
    ppa_blend_oper_config_t bc = {
        .in_bg = {.buffer = front, .pic_w = W, .pic_h = H, .block_w = W, .block_h = H, .blend_cm = PPA_BLEND_COLOR_MODE_RGB565},
        .in_fg = {.buffer = fg, .pic_w = W, .pic_h = H, .block_w = W, .block_h = H, .blend_cm = PPA_BLEND_COLOR_MODE_ARGB8888},
        .out = out565,
        .bg_alpha_update_mode = PPA_ALPHA_NO_CHANGE,
        .fg_alpha_update_mode = PPA_ALPHA_NO_CHANGE,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    bc.out.blend_cm = PPA_BLEND_COLOR_MODE_RGB565;
    t0 = now_us();
    for (int i = 0; i < N; i++) {
        ESP_RETURN_ON_ERROR(ppa_do_blend(blend, &bc), TAG, "blend");
    }
    b->ppa_blend_ms = (now_us() - t0) / 1000.0f / N;

    heap_caps_free(src);
    heap_caps_free(fg);
    ppa_unregister_client(srm);
    ppa_unregister_client(blend);
    ppa_unregister_client(fill);
    return ESP_OK;
}

static void bench_report(const bench_t *b)
{
    const float MB = FB_BYTES;
    ESP_LOGI(TAG, "---- bench (480x480 RGB565, %u bytes/frame) ----", (unsigned)FB_BYTES);
    ESP_LOGI(TAG, "refresh            %6.2f Hz (nominal %.2f)", b->refresh_hz, corep4x_display_nominal_hz());
    ESP_LOGI(TAG, "CPU fill 1 core    %6.2f ms  %6.1f MB/s", b->fill1_ms, MBPS(MB, b->fill1_ms));
    ESP_LOGI(TAG, "CPU fill 2 cores   %6.2f ms  %6.1f MB/s", b->fill2_ms, MBPS(MB, b->fill2_ms));
    ESP_LOGI(TAG, "cache writeback    %6.2f ms  %6.1f MB/s", b->wb_ms, MBPS(MB, b->wb_ms));
    ESP_LOGI(TAG, "CPU memcpy PSRAM   %6.2f ms  %6.1f MB/s (copy)", b->memcpy_ms, MBPS(MB, b->memcpy_ms));
    ESP_LOGI(TAG, "wave 1 core        %6.2f ms", b->wave1_ms);
    ESP_LOGI(TAG, "wave 2 cores       %6.2f ms  (x%.2f)", b->wave2_ms, b->wave1_ms / b->wave2_ms);
    ESP_LOGI(TAG, "-- STRIP: %d-row SRAM strips + AXI-GDMA copy --", STRIP_H);
    ESP_LOGI(TAG, "fill 2 cores       %6.2f ms  %6.1f MB/s", b->sfill2_ms, MBPS(MB, b->sfill2_ms));
    ESP_LOGI(TAG, "wave compute only  %6.2f ms  (1 core, SRAM, no copy)", b->wave_cpu_ms);
    ESP_LOGI(TAG, "wave 1 core        %6.2f ms", b->swave1_ms);
    ESP_LOGI(TAG, "wave 2 cores       %6.2f ms  (x%.2f vs DIRECT 2 cores)", b->swave2_ms, b->wave2_ms / b->swave2_ms);
    ESP_LOGI(TAG, "PPA fill           %6.2f ms  %6.1f MB/s", b->ppa_fill_ms, MBPS(MB, b->ppa_fill_ms));
    ESP_LOGI(TAG, "PPA scale x2       %6.2f ms  (240x240 -> 480x480)", b->ppa_scale_ms);
    ESP_LOGI(TAG, "PPA rotate 90      %6.2f ms", b->ppa_rot_ms);
    ESP_LOGI(TAG, "PPA blend ARGB8888 %6.2f ms", b->ppa_blend_ms);
}

static void bench_draw(uint16_t *fb, const bench_t *b)
{
    char s[64];
    const uint16_t white = 0xFFFF, gray = rgb565(150, 150, 150), cyan = rgb565(80, 220, 255);
    rect(fb, 0, 0, W, H, rgb565(10, 14, 24));
    text(fb, 16, 16, 3, cyan, "COREP4X BENCH");
    text(fb, 16, 48, 2, gray, "480X480 RGB565 / MS PER FRAME");
    int y = 80;
    const struct { const char *name; float v; } rows[] = {
        {"CPU FILL 1C", b->fill1_ms}, {"CPU FILL 2C", b->fill2_ms}, {"CACHE WB", b->wb_ms},
        {"WAVE 1C", b->wave1_ms}, {"WAVE 2C", b->wave2_ms},
        {"STRIP FILL 2C", b->sfill2_ms}, {"STRIP WAVE 1C", b->swave1_ms}, {"STRIP WAVE 2C", b->swave2_ms},
        {"PPA FILL", b->ppa_fill_ms}, {"PPA SCALE X2", b->ppa_scale_ms}, {"PPA ROT 90", b->ppa_rot_ms},
        {"PPA BLEND", b->ppa_blend_ms},
    };
    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++, y += 28) {
        text(fb, 16, y, 2, gray, rows[i].name);
        snprintf(s, sizeof(s), "%7.2f", rows[i].v);
        text(fb, 300, y, 2, white, s);
    }
    snprintf(s, sizeof(s), "REFRESH %.2f HZ", b->refresh_hz);
    text(fb, 16, y + 6, 2, cyan, s);
}

/* ------------------------------------------------------------------ */

void app_main(void)
{
    vTaskPrioritySet(NULL, 5);
    ESP_ERROR_CHECK(corep4x_board_init());
    ESP_ERROR_CHECK(corep4x_display_init()); /* 以後の present() はこのコア (0) から呼ぶ */
    ESP_ERROR_CHECK(corep4x_backlight_set(100));

    for (int i = 0; i < 256; i++) {
        s_sin[i] = (uint8_t)(127.5f + 127.5f * sinf(i * 2.0f * (float)M_PI / 256.0f));
    }
    wave_t *wv = heap_caps_malloc(sizeof(wave_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    assert(wv);
    for (int i = 0; i < 256; i++) {
        float a = i * 2.0f * (float)M_PI / 256.0f;
        wv->pal[i] = rgb565((int)(128 + 127 * sinf(a)), (int)(128 + 127 * sinf(a + 2.094f)),
                            (int)(128 + 127 * sinf(a + 4.189f)));
    }

    s_go = xSemaphoreCreateBinary();
    s_done = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(worker_task, "worker1", 4096, NULL, 5, NULL, 1);
    strip_init();

    bench_t b;
    ESP_ERROR_CHECK(run_bench(&b, wv));
    bench_report(&b);
    bench_draw(corep4x_display_back(), &b);
    corep4x_display_present(FB_BYTES);
    vTaskDelay(pdMS_TO_TICKS(6000));

    /* 連続描画 */
    char line1[48] = "", line2[48] = "";
    int64_t acc_render = 0, acc_overlay = 0, acc_wb = 0, acc_wait = 0;
    int frames = 0;
    int64_t t_report = now_us();
    uint32_t scanned0 = corep4x_display_frames_scanned();
    for (uint32_t f = 0;; f++) {
        int64_t t0 = now_us();
        uint16_t *fb = corep4x_display_back();
        wave_setup(wv, f);
        run_rows(wave_rows, fb, wv, true, true); /* STRIP: DMA がフレームバッファへ書く */
        int64_t t1 = now_us();
        /* 文字は CPU が上 52 行に描く。DMA が書いた後なので、古いキャッシュ行を先に捨てる */
        const size_t ov_bytes = 52 * W * 2; /* 49920 B = 64 B x 780 */
        esp_cache_msync(fb, ov_bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
        rect(fb, 0, 0, W, 52, 0);
        text(fb, 8, 6, 2, 0xFFFF, line1);
        text(fb, 8, 30, 2, rgb565(160, 160, 160), line2);
        int64_t t2 = now_us();
        esp_cache_msync(fb, ov_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
        int64_t t3 = now_us();
        corep4x_display_present(0);
        int64_t t4 = now_us();

        acc_render += t1 - t0;
        acc_overlay += t2 - t1;
        acc_wb += t3 - t2;
        acc_wait += t4 - t3;
        frames++;
        if (t4 - t_report >= 2000000) {
            float sec = (t4 - t_report) / 1e6f;
            float fps = frames / sec;
            float hz = (corep4x_display_frames_scanned() - scanned0) / sec;
            float r = acc_render / 1000.0f / frames, o = acc_overlay / 1000.0f / frames;
            float w = acc_wb / 1000.0f / frames, q = acc_wait / 1000.0f / frames;
            snprintf(line1, sizeof(line1), "FPS %.1f  PANEL %.1f HZ", fps, hz);
            snprintf(line2, sizeof(line2), "DRAW %.2f WB %.2f WAIT %.2f MS", r + o, w, q);
            ESP_LOGI(TAG, "fps %.2f (panel %.2f Hz) | draw %.2f ms (wave %.2f, text %.2f) wb %.2f ms wait %.2f ms | extra waits %u",
                     fps, hz, r + o, r, o, w, q, (unsigned)corep4x_display_extra_waits());
            acc_render = acc_overlay = acc_wb = acc_wait = 0;
            frames = 0;
            t_report = t4;
            scanned0 = corep4x_display_frames_scanned();
        }
    }
}
