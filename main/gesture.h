#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum { NONE, TAP, HOLD, BATTERY } Gesture;
typedef struct {
    int x,y;
    int64_t start;
    bool down, held, second, armed;
} Touch;

// 1 回目は直ちに反応する。2 回目だけは指を離すまで長押しと区別する。
static inline Gesture gesture_update(Touch *p,bool down,int x,int y,int64_t now)
{
    int64_t elapsed=now-p->start;
    if (down && !p->down) {
        int dx=x-p->x, dy=y-p->y;
        bool second=p->armed && elapsed<=360000 && dx*dx+dy*dy<=56*56;
        *p=(Touch){.x=x,.y=y,.start=now,.down=true,.second=second};
        return second?NONE:TAP;
    }
    if (down && !p->held && elapsed>=550000) {
        p->held=true;
        return HOLD;
    }
    if (!down && p->down) {
        p->down=false;
        p->armed=!p->second && !p->held;
        if (p->second && !p->held) return BATTERY;
    }
    return NONE;
}
