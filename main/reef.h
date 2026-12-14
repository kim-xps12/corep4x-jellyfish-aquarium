#pragma once
#include <stdint.h>

// 背景の拡大転送用の作業領域。
#define REEF_LIGHT_BYTES (160*160*2)
void reef_init(uint16_t *background);
void reef_tap(int x, int y);
void reef_frame(uint16_t *frame, float dt);
void reef_hold(void);
void reef_tilt(float gx,float gy);
void reef_voltage(uint16_t mv);
void reef_show_battery(void);
int reef_millivolts(void);
int reef_percent(void);
