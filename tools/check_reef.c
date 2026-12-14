// Mac で座標変換、分裂・合流と 2 コアの分担境界を検査する。
// 内部状態の検査のため、このテストだけは実装を直接読み込む。
#include <assert.h>
#include <stdio.h>
#include "../main/reef.c"
#include "../main/gesture.h"

static uint16_t backgrounds[REEF_LIGHT_BYTES/2], pixels[W*W], reference[W*W];
static void run_frames(int n)
{
    while (n--) reef_frame(pixels,1.f/60);
}

static void feed(int mv)
{
    for (int i=0;i<14;i++) reef_voltage(mv);
}

static void test_battery(void)
{
    Touch g={0};
    assert(gesture_update(&g,true,10,10,0)==TAP);
    assert(gesture_update(&g,false,0,0,40000)==NONE);
    assert(gesture_update(&g,true,12,15,230000)==NONE);
    assert(gesture_update(&g,false,0,0,300000)==BATTERY);
    assert(gesture_update(&g,true,12,15,350000)==TAP);
    assert(gesture_update(&g,false,0,0,390000)==NONE);
    assert(gesture_update(&g,true,80,15,480000)==TAP);
    assert(gesture_update(&g,true,80,15,1030000)==HOLD);
    assert(gesture_update(&g,false,0,0,1200000)==NONE);
    assert(gesture_update(&g,true,10,10,1300000)==TAP);
    assert(gesture_update(&g,false,0,0,1400000)==NONE);
    assert(gesture_update(&g,true,10,10,1680000)==TAP);
    assert(gesture_update(&g,false,0,0,1700000)==NONE);
    assert(gesture_update(&g,true,10,10,1800000)==NONE);
    assert(gesture_update(&g,true,10,10,2400000)==HOLD);
    assert(gesture_update(&g,false,0,0,2500000)==NONE);

    feed(4176);
    assert(reef_percent()==100 && !slow);
    reef_voltage(3050);
    assert(reef_percent()==100);
    feed(3300+8*(BATTERY_LOW+1));
    assert(!slow);
    feed(3300+8*BATTERY_LOW);
    assert(slow);
    reef_show_battery();
    run_frames(225);
    assert(swim_rate<.14f && badge_age<4);
    double start=swim_time;
    run_frames(60);
    assert(fabs(swim_time-start-.125)<.005 && badge_age>4);
    feed(3300+8*(BATTERY_RESUME-1));
    assert(slow);
    feed(3300+8*BATTERY_RESUME);
    assert(!slow);
    run_frames(240);
    assert(swim_rate>.99f);
    feed(0);
    assert(reef_percent()==-1 && !slow);
    reef_show_battery();
    run_frames(1);
    feed(4176);
}

int main(void)
{
    reef_init(backgrounds);
    test_battery();
    run_frames(1);
    // 両方向に一周し、180 度境界や回転方向の反転で飛ばないか確認する。
    for (int i=0;i<=720;i++) {
        float angle=(i<=360 ? i : 720-i)*.01745329252f;
        if (i%200==0) reef_show_battery();
        Rotation previous=rotation;
        reef_tilt(-sinf(angle),cosf(angle));
        run_frames(1);
        float step=atan2f(rotation.s*previous.c-rotation.c*previous.s,
                          rotation.c*previous.c+rotation.s*previous.s);
        assert(fabsf(step)<.084f);
        assert(cosf(angle)*rotation.c+sinf(angle)*rotation.s>.97f);
        reef_tap(i%2*479,(i/2)%2*479);
        assert(fabsf(screen_x(wave.x,wave.y,rotation)-i%2*479)<.001f);
        assert(fabsf(screen_y(wave.x,wave.y,rotation)-(i/2)%2*479)<.001f);
    }
    for (int q=0;q<8;q++) {
        float angle=q*.7853981634f;
        reef_tilt(-sinf(angle),cosf(angle));
        run_frames(75);
        assert(fabsf(rotation.c-cosf(angle))<.001f && fabsf(rotation.s-sinf(angle))<.001f);
        reef_tilt(0,0);
        run_frames(50);
        assert(fabsf(rotation.c-cosf(angle))<.001f && fabsf(rotation.s-sinf(angle))<.001f);
        for (int x=0;x<W;x+=53) for (int y=0;y<W;y+=53) {
            reef_tap(x,y);
            assert(fabsf(screen_x(wave.x,wave.y,rotation)-x)<.001f);
            assert(fabsf(screen_y(wave.x,wave.y,rotation)-y)<.001f);
        }
        Animal *p=&jelly[N-1];
        reef_tap(screen_x(p->x,p->y,rotation),screen_y(p->x,p->y,rotation));
        reef_hold();
        run_frames(105);
        assert(active==N+1);
        // コアごとの描画範囲を変えても同じ結果になること。
        memset(pixels,0,sizeof pixels);
        render_band((Band){0,W});
        memcpy(reference,pixels,sizeof pixels);
        for (int y=1;y<W;y+=37) {
            memset(pixels,0,sizeof pixels);
            render_band((Band){y,W});
            render_band((Band){0,y});
            assert(!memcmp(reference,pixels,sizeof pixels));
        }
        run_frames(385);
        assert(active==N);
    }
    reef_tilt(0,1);
    run_frames(420);
    assert(rotation.c>.999f);
    reef_tilt(.49f,.76f);
    run_frames(90);
    assert(direction==1 && school_age<6);
    puts("OK");
}
