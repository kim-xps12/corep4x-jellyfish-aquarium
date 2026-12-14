#include <stdio.h>
#include "reef.h"
static uint16_t bg[REEF_LIGHT_BYTES/2], pixels[480*480];
int main(void)
{
    reef_init(bg);
    for (int i=0;i<720;i++) {
        if (i%15==0) reef_voltage(i<240?4176:i<480?3436:3890);
        if (i%240==20) reef_show_battery();
        if (i==400) reef_tilt(-.5f,.85f);
        if (i==500) reef_tilt(0,1);
        reef_frame(pixels,1.f/60);
        if (fwrite(pixels,sizeof pixels,1,stdout)!=1) return 1;
    }
}
