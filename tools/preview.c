// Mac で実機と同じ RGB565 を出力。タップ、長押し、左右への傾きを模擬。
#include <stdio.h>
#include <stdlib.h>
#include "reef.h"

static uint16_t bg[REEF_LIGHT_BYTES/2], pixels[480*480];

int main(int argc, char **argv)
{
    const int frames = argc > 1 ? atoi(argv[1]) : 840;
    reef_init(bg);
    for (int i = 0; i < frames; ++i) {
        if (i == 120) reef_tap(238, 207);
        if (i == 640) reef_tap(362, 287);
        if (i==154) reef_hold();
        if (i==186) reef_tilt(.49f, .72f);
        if (i==320) reef_tilt(0, 0);
        if (i==550) reef_tilt(-.52f, .72f);
        reef_frame(pixels, 1.f/60);
        if (fwrite(pixels, sizeof pixels, 1, stdout) != 1) return 1;
    }
    return 0;
}
