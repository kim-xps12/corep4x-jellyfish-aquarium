#include "corep4x_board.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "reef.h"
#include "gesture.h"

static i2c_master_dev_handle_t touch;
typedef struct { int x,y; Gesture kind; bool second; } Tap;
static QueueHandle_t taps, gravity, voltage;
static i2c_master_dev_handle_t imu;
typedef struct { int16_t x,y,z; } Accel;

static esp_err_t init_accel(void)
{
    i2c_device_config_t cfg={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x6a,.scl_speed_hz=400000};
    i2c_master_dev_handle_t dev;
    esp_err_t err=i2c_master_bus_add_device(corep4x_i2c_bus(),&cfg,&dev);
    if (err!=ESP_OK) return err;
    uint8_t reg=0x0f, id=0;
    err=i2c_master_transmit_receive(dev,&reg,1,&id,1,20);
    if (err!=ESP_OK || (id&0x7f)!=0x6a) return ESP_ERR_NOT_FOUND;
    // LSM6DS3TR-C。連続読み取り、上下バイトの同時更新、52 Hz、±2 g。
    const uint8_t control[]={0x12,0x44}, accel[]={0x10,0x30};
    err=i2c_master_transmit(dev,control,2,20);
    if (err==ESP_OK) err=i2c_master_transmit(dev,accel,2,20);
    if (err==ESP_OK) imu=dev;
    return err;
}

static esp_err_t touch_init(void)
{
    esp_err_t err = corep4x_touch_reset();
    if (err != ESP_OK) return err;
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x58, .scl_speed_hz = 400000
    };
    err = i2c_master_bus_add_device(corep4x_i2c_bus(), &cfg, &touch);
    if (err != ESP_OK) return err;
    // 工場出荷ファームの CST3530 初期化順。通常モードへ戻す。
    const uint8_t commands[][4] = {
        {0xd0,0,4,0}, {0xd0,0,4,0}, {0xd0,0,0,0}, {0xd0,0,12,0}, {0xd0,0,1,0}
    };
    for (int i = 0; i < 5; ++i) {
        err = i2c_master_transmit(touch, commands[i], 4, 20);
        if (err != ESP_OK) return err;
        if (i < 2) vTaskDelay(pdMS_TO_TICKS(20));
    }
    return ESP_OK;
}

static esp_err_t poll_touch(void)
{
    static Touch state;
    const uint8_t read_points[] = {0xd0,7,0,0}, ack[] = {0xd0,0,2,0xab}, reg = 0;
    uint8_t data[29];
    esp_err_t err = i2c_master_transmit(touch, read_points, 4, 20);
    if (err != ESP_OK) return err;
    err = i2c_master_transmit_receive(touch, &reg, 1, data, 9, 20);
    if (err != ESP_OK) return err;
    int skip = data[3] >> 4, points = data[3] & 15;
    int total = skip + points;
    if (total > 1 && total <= 5)
        err = i2c_master_transmit_receive(touch, &reg, 1, data+9, 5*(total-1), 20);
    esp_err_t done = i2c_master_transmit(touch, ack, 4, 20);
    if (err != ESP_OK) return err;
    if (done != ESP_OK) return done;
    if (total > 5) return ESP_ERR_INVALID_RESPONSE;
    bool down = points && (data[8] >> 4);
    int x=0, y=0;
    if (down) {
        const uint8_t *p=data+4+5*skip;
        x=p[0] | ((p[3]&15)<<8);
        y=p[1] | ((p[3]&240)<<4);
        if (x>=480 || y>=480) return ESP_ERR_INVALID_RESPONSE;
    }
    Gesture event=gesture_update(&state,down,479-x,479-y,esp_timer_get_time());
    if (event!=NONE) {
        Tap point={state.x,state.y,event,state.second};
        xQueueSend(taps,&point,0);
        ESP_LOGI("reef","%s %d %d",event==BATTERY?"double":event==HOLD?"hold":"tap",point.x,point.y);
    }
    return ESP_OK;
}

// 描画中の短いタップも拾う。I2C は初期化完了後、このタスクだけが使う。
static void touch_task(void *unused)
{
    int errors = 0, tick=0;
    int64_t next_sample=0;
    for (;;) {
        esp_err_t err = touch ? poll_touch() : ESP_OK;
        if (imu && tick++%2==0) {
            uint8_t reg=0x28;
            Accel a;
            if (i2c_master_transmit_receive(imu,&reg,1,(uint8_t *)&a,sizeof a,10)==ESP_OK)
                xQueueOverwrite(gravity,&a);
        }
        int64_t now=esp_timer_get_time();
        if (now>=next_sample) {
            uint16_t mv;
            if (corep4x_battery_mv(&mv)!=ESP_OK) mv=0;
            xQueueOverwrite(voltage,&mv);
            next_sample=now+250000;
        }
        if (err != ESP_OK && ++errors % 100 == 1)
            ESP_LOGW("reef", "touch error %d: %s", errors, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(err == ESP_OK ? 10 : 50));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(corep4x_board_init());
    ESP_ERROR_CHECK(corep4x_display_init_buffers(3));
    esp_err_t status = touch_init();
    if (status != ESP_OK) ESP_LOGW("reef", "touch init: %s", esp_err_to_name(status));
    status=init_accel();
    ESP_LOGI("reef","LSM6DS3TR-C %s",esp_err_to_name(status));
    uint16_t *bg = heap_caps_aligned_alloc(64,REEF_LIGHT_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    assert(bg);
    reef_init(bg);
    int64_t last = esp_timer_get_time(), report = last;
    int frames = 0, missed=0, peak=0;
    uint32_t previous=0;
    Accel a={0};
    ESP_ERROR_CHECK(corep4x_backlight_set(85));
    {
        voltage=xQueueCreate(1,sizeof(uint16_t));
        assert(voltage);
        gravity=xQueueCreate(1,sizeof(Accel));
        taps=xQueueCreate(4,sizeof(Tap));
        assert(gravity && taps);
        BaseType_t ok=xTaskCreatePinnedToCore(touch_task,"touch",4096,NULL,4,NULL,1);
        if (ok!=pdPASS) ESP_LOGE("reef","touch task failed");
    }
    for (;;) {
        Tap point;
        uint16_t mv;
        if (xQueueReceive(voltage,&mv,0)) reef_voltage(mv);
        while (xQueueReceive(taps,&point,0)) {
            if (point.kind==BATTERY) reef_show_battery();
            else {
                if (point.kind==TAP || point.second) reef_tap(point.x,point.y);
                if (point.kind==HOLD) reef_hold();
            }
        }
        // M5CoreP4X-UserDemo の基板座標は (raw_y,-raw_x)。重力方向に変換。
        if (gravity && xQueueReceive(gravity,&a,0))
            reef_tilt(-a.y/16384.f,a.x/16384.f);
        int64_t now = esp_timer_get_time();
        reef_frame(corep4x_display_back(), (now-last)*1e-6f);
        int render=(int)(esp_timer_get_time()-now);
        if (render>peak) peak=render;
        last = now;
        corep4x_display_present(COREP4X_FB_BYTES);
        uint32_t scan=corep4x_display_frames_scanned();
        if (!previous) {
            report=esp_timer_get_time();
            previous=scan;
            peak=0;
            continue;
        }
        if (scan-previous>1) missed+=scan-previous-1;
        previous=scan;
        ++frames;
        now=esp_timer_get_time();
        if (now-report >= 5000000) {
            ESP_LOGI("reef","%.2f fps, %d frames, missed %d, max %d us, accel %d %d %d",
                     frames*1e6/(now-report),frames,missed,peak,a.x,a.y,a.z);
            ESP_LOGI("reef","VBAT %d mV, %d%%",reef_millivolts(),reef_percent());
            missed=peak=0;
            report = now;
            frames = 0;
        }
    }
}
