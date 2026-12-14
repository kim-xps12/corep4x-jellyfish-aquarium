// 一周する間に 2 回タップする。
#include "reef.h"
#include <math.h>
#include <stdio.h>
static uint16_t background[REEF_LIGHT_BYTES/2], frame[480*480];
int main(void)
{
    reef_init(background);
    for (int i=0;i<600;i++) {
        float t=i/60.f;
        float a=t<1?0:t<3?(t-1)*.78539816f:t<4?1.57079633f:
                t<8?1.57079633f+(t-4)*1.17809725f:6.28318531f;
        reef_tilt(-sinf(a),cosf(a));
        if (i==117 || i==350) reef_tap(255,260);
        reef_frame(frame,1.f/60);
        if (fwrite(frame,sizeof frame,1,stdout)!=1) return 1;
    }
}
