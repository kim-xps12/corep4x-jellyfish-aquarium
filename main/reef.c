#ifdef ESP_PLATFORM
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_timer.h"
#include "corep4x_board.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#endif
#include "reef.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { W=480, N=5, TEX=384 };
// 論理座標で泳ぎを計算し、描画時だけ液晶の向きに変換する。
typedef struct {float c,s;} Rotation;
static Rotation rotation={1,0};
static inline float screen_x(float x,float y,Rotation q)
{
    return 239.5f+q.c*(x-239.5f)-q.s*(y-239.5f);
}
static inline float screen_y(float x,float y,Rotation q)
{
    return 239.5f+q.s*(x-239.5f)+q.c*(y-239.5f);
}

// 背景だけを 1/3 の解像度で回し、斜めのときも画面の四隅まで覆う。
enum { SCALE=3, SIDE=W/SCALE, SKY=232 };
static uint16_t sky[SKY][SKY];
static uint16_t *bg, *fb;

static void rotate_light(Rotation q)
{
    const int dx=(int)roundf(q.c*65536), dy=(int)roundf(-q.s*65536);
    for (int y=0;y<SIDE;y++) {
        int a=(SKY<<15)+((1-SIDE)*dx-(2*y+1-SIDE)*dy)/2;
        int b=(SKY<<15)+((1-SIDE)*dy+(2*y+1-SIDE)*dx)/2;
        for (int x=0;x<SIDE;x++,a+=dx,b+=dy)
            bg[y*SIDE+x]=sky[b>>16][a>>16];
    }
}
static double time_s;
static uint32_t seed = 73;
static struct {float x,y,speed,brightness;} dust[320];
// 三角関数の計算が集中する触手とひだには、線形補間した1周期の表を使う。
static float sine[1025];
static inline float oscillate(float angle)
{
    float pos=angle*162.97466f;
    int i=(int)(pos+65536.f)-65536;
    float f=pos-i;
    i &= 1023;
    return sine[i]+f*(sine[i+1]-sine[i]);
}
static float noise(void)
{
    seed = 1664525u*seed + 1013904223u;
    return (seed>>8)*(1.f/16777216);
}
static float sq(float x) { return x*x; }
static float cap(float a) { return fminf(1,fmaxf(a,0)); }
static int limit(int v,int max) { return v>max ? max : v; }
static uint16_t rgb(int r,int g,int b)
{
    return (limit(r,255)>>3)<<11 | (limit(g,255)>>2)<<5 | (limit(b,255)>>3);
}
// RGB565 の各成分の間に空きビットを置き、桁上がりした成分だけを最大値にする。
static inline uint32_t unpack(uint32_t v)
{
    return (v | (v<<16)) & 0x07e0f81fu;
}
static inline void add(uint16_t *dst, uint32_t color)
{
    uint32_t sum=unpack(*dst)+color;
    uint32_t carry=sum & 0x08010020u;
    if (carry) sum |= carry-((carry & 0x10020u)>>5)-((carry & 0x08000000u)>>6);
    *dst=(sum & 0xf81f) | ((sum>>16)&0x7e0);
}

// VBAT は 250 ms ごと。直近の標本を並べ、上下の外れ値を除いた平均を使う。
enum { BATTERY_LOW=20, BATTERY_RESUME=BATTERY_LOW+5, SAMPLES=14 };
static int millivolts, percent=-1, slow;
static float swim_rate=1, badge_age=10;
static double swim_time;

int reef_millivolts(void) { return millivolts; }
int reef_percent(void) { return percent; }
void reef_show_battery(void) { badge_age=0; }

void reef_voltage(uint16_t mv)
{
    static uint16_t values[SAMPLES];
    static int n, head, failures;
    if (mv<2000 || mv>4600) {
        if (failures<4 && ++failures==4) {
            n=head=millivolts=0;
            percent=-1;
        }
        return;
    }
    failures=0;
    values[head]=mv;
    head=(head+1)%SAMPLES;
    if (n<SAMPLES) ++n;
    uint16_t sorted[SAMPLES];
    for (int i=0;i<n;i++) {
        int j=i;
        while (j>0 && sorted[j-1]>values[i]) {
            sorted[j]=sorted[j-1];
            --j;
        }
        sorted[j]=values[i];
    }
    int trim=n/7, sum=0, count=n-2*trim;
    for (int i=trim;i<n-trim;i++) sum+=sorted[i];
    millivolts=(sum+count/2)/count;
    // M5Unified の Power_Class::getBatteryLevel と同じ線形近似。
    percent=millivolts<=3300 ? 0 : limit((millivolts-3300)/8,100);
    if (n>=4) {
        if (percent<=BATTERY_LOW) slow=1;
        if (percent>=BATTERY_RESUME) slow=0;
    }
}

static uint32_t ink[2][256];
// 画素内の位置で明るさを分け、色は表から取得する。
typedef struct { int lo, hi; } Band;
static inline void dot(Band band,float x,float y,float a,int pink)
{
    int u=(int)x, v=(int)y;
    if (x<0 || y<0 || u>=W-1 || v>=band.hi || v+1<band.lo) return;
    uint16_t *p=fb+v*W+u;
    const uint32_t *table=ink[pink];
    x-=u;
    y-=v;
    float bottom=y*a, top=a-bottom;
    if (v>=band.lo) {
        add(p,table[(int)(top*(1-x))]);
        add(p+1,table[(int)(top*x)]);
    }
    if (v+1<band.hi) {
        add(p+W,table[(int)(bottom*(1-x))]);
        add(p+W+1,table[(int)(bottom*x)]);
    }
}

// 傘の断面。手前と奥の縁、放射状の筋と4つの生殖腺を別々に計算する。
static uint8_t dome[TEX][TEX];
static uint32_t palette[3][256];

static void colors(uint32_t *pal, float power, int pink)
{
    for (int i=0;i<256;i++) {
        float glow=i<64 ? i/63.f : 0;
        float shade=i<64 ? 0 : ((i-64)%24)/20.f;
        float rose=i<64 ? 0 : ((i-64)/24)/7.f;
        float r=power*(shade*105+rose*149+glow*15);
        float g=power*(shade*197+rose*71+glow*36);
        float b=power*(shade*313+rose*48+glow*89);
        pal[i]=unpack(pink ? rgb(b,g*.96f+r*.37f,r+g*.64f) : rgb(r,g,b));
    }
}
static void make_dome(void)
{
    for (int j=0;j<TEX;j++) for (int i=0;i<TEX;i++) {
        float x=(i-192)/124.f, y=(j-192)/124.f-.41f;
        float glow=sq(cap(1-.39f*(x*x+sq(y+.41f))))*cap((1.61f-x*x-sq(y+.41f))*2.25f);
        dome[j][i]=(int)(63*glow+.5f);
        float d=1-x*x;
        if (d<=0) continue;
        float z=sqrtf(d), angle=asinf(x);
        float top=-.86f*z;
        float edge=.059f*cosf(18*angle)+.018f*sinf(39*angle);
        float front=-(.145f+edge)*z, back=(.17f-edge)*z;
        if (y<top || y>back) continue;
        float h=(y-top)/z;
        float a=atan2f(x,sqrtf(fmaxf(0,d-sq(y/.91f))));
        float vein=cosf(12*a+.33f*sinf(y*8));
        float rim=expf(-16*(y-top)*z);
        float fold=expf(-35*fabsf(y-front));
        float shine=.28f+.42f*rim+.32f*fold+.15f*expf(-12*fabsf(y-back));
        shine+=.055f*vein+.18f*powf(.5f+.5f*vein,16)+.11f*noise();
        shine+=.065f*sq(cosf(57*a+2*sinf(y*11)))*h;
        if (y>front) shine*=.54f;
        float rose=0;
        for (int k=0;k<4;k++) {
            float t=k*1.5707963f+.46f;
            float u=(x-.206f*cosf(t)), v=(y+.41f-.117f*sinf(t))*1.75f;
            float radius=hypotf(u,v);
            float phase=atan2f(v,u);
            rose+=expf(-sq((radius-.141f)*23))*(.54f+.33f*sq(cosf(13*phase)))
                    *cap(1+cosf(phase-t));
        }
        int level=limit((int)((shine*180+36*glow)/9.85f+.5f),23);
        int tint=limit((int)(7*rose+2*fold+.5f),7);
        dome[j][i]=64+level+24*tint;
    }
}

static void make_fish(void);

void reef_init(uint16_t *background)
{
    bg=background;
    seed=725;
    for (int i=0;i<320;i++) {
        dust[i].x=noise()*W;
        dust[i].y=noise()*W;
        dust[i].speed=1+noise()*6;
        float z=noise();
        dust[i].brightness=12+77*z*sq(sq(z));
    }
    seed=73;
    for (int i=0;i<=1024;i++) sine[i]=sinf(i*.00613592315f);
    make_dome();
    make_fish();
    for (int i=0;i<256;i++) {
        ink[0][i]=unpack(rgb(i*.53f+4,i*.93f+2,i*1.64f+4));
        ink[1][i]=unpack(rgb(i*1.4f+4,i*.83f+2,i*1.64f+4));
    }
    colors(palette[0],.53f,0);
    colors(palette[1],.94f,1);
    colors(palette[2],.94f,0);
    for (int j=0;j<SKY;j++) for (int i=0;i<SKY;i++) {
        float x=(i-(SKY-SIDE)/2)*SCALE+1;
        float y=(j-(SKY-SIDE)/2)*SCALE+1;
        float u=(x-265.f)/(y+360), v=fminf(1,y/480.f);
        float rays=.47f+.21f*cosf(24*u)+.13f*sinf(48*u)+.06f*cosf(97*u);
        float blue=expf(-sq(u*2.6f))*(1-v)*(.52f+rays*(1-v));
        float grain=2+4*noise();
        sky[j][i]=rgb(2+blue*13+grain,4+blue*49+grain*.5f,
                       13+blue*77+grain+21*(1-v));
    }
}

typedef struct {
    float home_x,home_y,size,tilt;
    float x,y,angle,tx,ty,energy,offset_x,offset_y;
    float phase, folds, power, w, h, s, c;
    uint32_t bright[256];
    const uint32_t *pal;
} Animal;
static Animal jelly[N+1]={
    {.home_x=72,.home_y=95,.size=22,.tilt=-.32f}, {.home_x=392,.home_y=93,.size=16,.tilt=.48f}, {.home_x=405,.home_y=316,.size=28,.tilt=.24f},
    {.home_x=104,.home_y=259,.size=38,.tilt=-.71f}, {.home_x=268,.home_y=175,.size=108,.tilt=.38f}
};
static float target_x, target_y, flow_x, flow_y;
static float split_age=10, separation;
static int active=N, selected=-1;
static float school_age=10, direction;
static int last_side;
static struct { float x,y,age; } wave={0,0,10};

void reef_tap(int px,int py)
{
    Rotation inv={rotation.c,-rotation.s};
    float x=screen_x(px,py,inv), y=screen_y(px,py,inv);
    wave.x=x;
    wave.y=y;
    wave.age=0;
    float best=1e9f;
    int pick=N-1;
    for (int i=0;i<active;i++) {
        Animal *p=&jelly[i];
        float dist=hypotf(x-p->x,y-p->y)-p->size*.72f;
        if (dist<best) { best=dist; pick=i; }
    }
    selected=best<30 ? pick : -1;
    Animal *p=&jelly[pick];
    float dx=x-p->x,dy=y-p->y, scale=fminf(.85f,124/(1+hypotf(dx,dy)));
    p->tx=best<12 ? 41*sinf(p->angle) : dx*scale;
    p->ty=best<12 ? -43*cosf(p->angle) : dy*scale;
    p->energy=1;
}

void reef_hold(void)
{
    if (selected<N-1) return;
    if (split_age<6) {
        if (split_age>1) split_age=6;
        return;
    }
    if (split_age<8) return;
    jelly[N]=(Animal){.home_x=268,.home_y=175,.tilt=.38f};
    split_age=0;
}

void reef_tilt(float gx,float gy)
{
    target_x=fminf(1,fmaxf(-1,gx));
    target_y=fminf(1,fmaxf(-1,gy));
}

static float smooth(float f)
{
    f=cap(f);
    return f*f*(3-2*f);
}

// 画面に投影した重力の向きへ最短の角度で追従する。
// 真横や逆さをまたいでも角度差が飛ばないよう外積と内積を使う。
static float gx,gy;
static Rotation next_rotation(float dt)
{
    float k=1-expf(-dt*20);
    gx+=k*(target_x-gx);
    gy+=k*(target_y-gy);
    float gain=smooth((hypotf(gx,gy)-.13f)/.17f);
    if (gain<=0) return rotation;
    float error=atan2f(-gx*rotation.c-gy*rotation.s,gy*rotation.c-gx*rotation.s);
    float step=error*(1-expf(-dt*13))*gain;
    step=fmaxf(-5*dt,fminf(5*dt,step));
    float angle=atan2f(rotation.s,rotation.c)+step;
    return (Rotation){cosf(angle),sinf(angle)};
}

static void advance(float dt)
{
    // 水流と小魚の操作は最寄りの縦横方向を基準に保つ。斜めでは連続的に弱める。
    float ax=fabsf(gx), ay=fabsf(gy);
    float tilt=ay>=ax ? (gy>=0?gx:-gx) : (gx>=0?-gy:gy);
    float cue=tilt*smooth(fabsf(ay-ax)/.20f);
    flow_x+=cap(6*dt)*(cue-flow_x);
    flow_y=fmaxf(ax,ay);
    if (school_age<10) school_age+=dt;
    int side=cue>.35f?1:(cue<-.35f?-1:0);
    if (fabsf(cue)<.18f) last_side=0;
    if (side && side!=last_side && school_age>6) {
        direction=side;
        school_age=0;
        last_side=side;
    }
    if (split_age<10) split_age+=dt;
    separation=smooth(split_age/1.35f)*smooth((8-split_age)/2);
    jelly[N-1].size=108-32*separation;
    jelly[N].size=66*separation;
    active=jelly[N].size>4 ? N+1 : N;
}

// 尾びれの振幅別に小魚を用意し、斜めでも出力画素から逆算して描く。
enum { FISH_W=40, FISH_H=20 };
static uint16_t fish[7][FISH_H][FISH_W];
static void make_fish(void)
{
    for (int k=0;k<7;k++) for (int j=-18;j<=18;j++) {
        float u=j/18.f;
        float tail=cap((-u-.55f)*2.3f);
        float width=18*(.30f*sqrtf(cap(1-sq((u-.22f)/.78f)))+.32f*tail);
        for (int y=-9;y<=9;y++) {
            float m=y-tail*(k-3);
            if (fabsf(m)>width+.3f || (tail>.78f && fabsf(m)<width*.45f)) continue;
            int light=(int)((1-fabsf(m)/(width+1))*95);
            fish[k][y+10][j+20]=(abs(j-9)<=1 && y==0) ? 0xffff :
                (fabsf(m+1)<.5f ? rgb(94,224,214) : rgb(10,light+22,light+59));
        }
    }
}

static void draw_school(Band band)
{
    if (school_age>=6) return;
    for (int k=0;k<9;k++) {
        float f=school_age-k*.155f;
        float cx=direction>0 ? -24+f*126 : 504-f*126;
        if (cx< -22 || cx>502) continue;
        float cy=327+43*oscillate(k*2.4f)+26*oscillate(f*1.6f+k*.32f)+24*flow_y;
        float ox=screen_x(cx,cy,rotation), oy=screen_y(cx,cy,rotation);
        int len=10+(k*7)%9, rad=len+4;
        if (oy+rad<band.lo || oy-rad>band.hi) continue;
        int phase=(int)(3.5f+3*oscillate(f*11+k));
        float scale=18.f/len;
        int dx=(int)(scale*rotation.c*direction*65536), dy=(int)(-scale*rotation.s*65536);
        for (int y=(int)oy-rad;y<=(int)oy+rad;y++) {
            if (y<band.lo || y>=band.hi) continue;
            int start=(int)ox-rad, end=(int)ox+rad;
            if (start<0) start=0;
            if (end>=W) end=W-1;
            int a=(int)((20.5f+scale*direction*((start-ox)*rotation.c+(y-oy)*rotation.s))*65536);
            int b=(int)((10.5f+scale*((y-oy)*rotation.c-(start-ox)*rotation.s))*65536);
            for (int x=start;x<=end;x++,a+=dx,b+=dy) {
                if ((unsigned)a>=FISH_W*65536 || (unsigned)b>=FISH_H*65536) continue;
                uint16_t color=fish[phase][b>>16][a>>16];
                if (color) add(fb+y*W+x,unpack(color));
            }
        }
    }
}

static void move_jelly(int index,float dt)
{
    Animal *p=jelly+index;
    // 長時間運転でも位相をフレームごとに更新する。
    float t=fmod(swim_time, 628.3185307179587);
    double cycle=swim_time*(2.3+.12*index)+index*2.1;
    float phase=fmod(cycle, 6.283185307179586);
    float folds=fmod(cycle*.65, 628.3185307179587);
    float pulse=sinf(phase), e=p->energy;
    float urge=cap(5*(1-e))*e;
    float r=p->size;
    // 連打しても前の移動量を引き継ぐ。
    float gain=cap(dt*11);
    p->offset_x+=gain*(urge*p->tx-p->offset_x);
    p->offset_y+=gain*(urge*p->ty-p->offset_y);
    float x=p->home_x+29*sinf(t*.39f+index*3)+p->offset_x;
    float y=p->home_y+23*cosf(t*.53f+index*2)+r*.08f*pulse+p->offset_y;
    x+=flow_x*(18+.19f*r);
    y+=flow_y*(14+.13f*r);
    if (index==N-1) {
        x+=separation*62;
        y-=separation*25;
    } else if (index==N) {
        x=jelly[N-1].x+separation*(-166+14*sinf(t*2)+p->offset_x);
        y=jelly[N-1].y+separation*(82+36*cosf(t*1.5f)+p->offset_y);
    }
    p->x=x=fminf(W-r,fmaxf(r,x));
    p->y=y=fminf(W-.5f*r,fmaxf(r,y));
    p->angle=p->tilt+.32f*sinf(t*.48f+index*1.7f)+p->offset_x*.006f+.38f*flow_x;
    if (index==N) p->angle=jelly[N-1].angle-separation*.96f;
    float s=sinf(p->angle), c=cosf(p->angle);
    float w=r*(.95f+.087f*pulse-.21f*e*e*e), h=r*(1-.072f*pulse+.15f*e);
    p->energy=fmaxf(0,e-dt*.36f);
    int pink=index==3 || index==N;
    float power=(index<3?.53f:.94f)+e*.42f;
    p->s=s*rotation.c+c*rotation.s;
    p->c=c*rotation.c-s*rotation.s; p->w=w; p->h=h;
    p->phase=phase; p->folds=folds; p->power=power;
    p->pal=palette[index<3?0:(pink?1:2)];
    if (e>0) {
        colors(p->bright,power,pink);
        p->pal=p->bright;
    }
}

static void draw_jelly(int index, Band band, float t)
{
    const Animal *p=jelly+index;
    float r=p->size, x=screen_x(p->x,p->y,rotation), y=screen_y(p->x,p->y,rotation);
    if (y+3.5f*r<band.lo || y-3.5f*r>=band.hi) return;
    float s=p->s, c=p->c, w=p->w, h=p->h;
    float phase=p->phase, folds=p->folds, power=p->power;
    int pink=index==3 || index==N;
    // 触手は付け根から先へ進むほど、傘の収縮に遅れて揺れる。
    int segments=r>50 ? 32 : 14;
    int strands=r>92 ? 18 : r>50 ? 12 : 9;
    for (int k=0;k<strands;k++) {
        float root=oscillate(1.5707963f+k*2.4f)*.92f, len=r*(1.95f+.84f*oscillate(k*37.f));
        float prevx=0,prevy=0;
        for (int j=0;j<=segments;j++) {
            float f=(float)j/segments, v=f*len;
            float u=root*(w*(1-.62f*f)+.096f*r*oscillate(phase-f*7+k));
            u+=r*f*(.34f*oscillate(5*f-t+k*.6f)+.46f*oscillate(6*f-t*.72f));
            float px=x+c*u-s*v,py=y+s*u+c*v;
            if (j && fmaxf(py,prevy)>=band.lo-1 && fminf(py,prevy)<band.hi) {
                float dx=px-prevx,dy=py-prevy;
                int count=1+(int)fmaxf(fabsf(dx),fabsf(dy));
                for (int m=0;m<count;m++) {
                    float q=(float)m/count;
                    dot(band,prevx+q*dx,prevy+q*dy,power*(1-f*f)*(r>50?33:46),pink || k%6==0);
                }
            }
            prevx=px;
            prevy=py;
        }
    }

    // 口腕の薄いひだ。複数の曲線を重ねて帯状に描く。
    for (int k=0;k<4;k++) {
        int n=(int)(r*(1.66f+.13f*k));
        for (int j=0;j<n;j++) {
            float f=(float)j/n, v=j-.09f*r;
            float a=folds-13*f+k*3.7f;
            float u=r*((k-1.5f)*.17f+.16f*oscillate(a*.49f)+.23f*f*oscillate(6*f-t*.72f));
            float center=y+s*u+c*v;
            float reach=r*(.22f*fabsf(s)+.116f)+1;
            if (center+reach<band.lo || center-reach>=band.hi) continue;
            int lanes=r>92?7:r>50?4:3;
            float strength=(1-f*f)*power*fminf(1,r/69);
            for (int m=0;m<=lanes;m++) {
                float l=m*(2.f/lanes)-1;
                float du=u+r*(1-f)*.22f*l;
                float dv=v+r*.115f*oscillate(a+3*l)*oscillate(1.5707963f+5*l+a*.43f);
                dot(band,x+c*du-s*dv,y+s*du+c*dv,strength*((m==0||m==lanes)?89:51),pink || k%2);
            }
        }
    }

    // 交差する行だけを走査し、固定小数点で回転と伸縮を行う。
    const uint32_t *pal=p->pal;
    float du=c/w, dv=-s/h, norm=du*du+dv*dv;
    int step_x=(int)(du*124*65536), step_y=(int)(dv*124*65536);
    int rad=(int)(1.56f*fmaxf(w,h))+2;
    for (int j=-rad;j<=rad;j++) {
        int row=(int)y+j;
        if (row<band.lo || row>=band.hi) continue;
        float u0=j*s/w, v0=j*c/h+.02f;
        float mid=-(du*u0+dv*v0)/norm;
        float d=1.61f-sq(u0+mid*du)-sq(v0+mid*dv);
        if (d<=0) continue;
        float extent=sqrtf(d/norm);
        int start=(int)ceilf(mid-extent), end=(int)floorf(mid+extent);
        if (start<-(int)x) start=-(int)x;
        if (end>=W-(int)x) end=W-1-(int)x;
        if (start>end) continue;
        int a=(int)((192.5f+124*(u0+start*du))*65536);
        int b=(int)((192.5f+124*(v0+start*dv))*65536);
        uint16_t *dst=fb+row*W+(int)x+start;
        for (int i=start;i<=end;i++,a+=step_x,b+=step_y)
            add(dst++,pal[dome[b>>16][a>>16]]);
    }

}

// 残量表示。輪郭と文字は小さなマスクに描き、表示中だけ水槽と一緒に回す。
enum { BW=192, BH=48 };
static uint8_t mask[BH][BW];

static void stroke(int x0,int y0,int x1,int y1,int width,int color)
{
    int steps=abs(x1-x0)+abs(y1-y0)+1;
    for (int j=0;j<=steps;j++) {
        int x=x0+((x1-x0)*j)/steps, y=y0+((y1-y0)*j)/steps;
        for (int v=-width;v<=width;v++) for (int u=-width;u<=width;u++)
            if (u*u+v*v<=width*width && (unsigned)(y+v)<BH && (unsigned)(x+u)<BW)
                mask[y+v][x+u]=color;
    }
}

// 6×10 の座標で数字を描く。空白は線を切る位置。
static void numeral(int x,int y,int digit,int scale,int color)
{
    static const char *path[]={
        "105061685919080110", "033039 1959", "01105061630969",
        "006034546568591908", "5059 500666", "60000444556658691908",
        "50100208195968655404", "006029", "105061635414030110 145465685919080514",
        "65150401105061685919", "0565"
    };
    // 各点の最初の数字が横、次が縦。
    int px=-1,py=0;
    for (const char *s=path[digit];*s;) {
        if (*s==' ') {px=-1; ++s; continue;}
        int u=x+(*s++-'0')*scale, v=y+(*s++-'0')*scale;
        if (px>=0) stroke(px,py,u,v,scale==2?1:0,color);
        px=u; py=v;
    }
}

static void build_badge(int pct,int cv)
{
    memset(mask,0,sizeof mask);
    for (int y=0;y<BH;y++) for (int x=0;x<BW;x++) {
        int dx=abs(2*x-BW+1)-(BW-BH), dy=2*y-BH+1;
        int d=(dx>0?dx*dx:0)+dy*dy;
        if (d<BH*BH) mask[y][x]=d>=(BH-2)*(BH-2)?2:1;
    }
    // 電池の輪郭と残量
    for (int y=15;y<=32;y++) for (int x=16;x<=46;x++) {
        if ((x==16 || x==46) && (y==15 || y==32)) continue;
        if (x<18 || x>44 || y<17 || y>30) mask[y][x]=3;
        if (y>=19 && y<=28 && x>=20 && x<20+(23*pct+50)/100) mask[y][x]=4;
    }
    stroke(49,21,49,26,1,3);
    int x=pct==100 ? 56 : pct>=10 || pct<0 ? 64 : 72;
    if (pct==100) { numeral(x,15,1,2,3); x+=16; }
    if (pct>=10 || pct<0) { numeral(x,15,pct<0?10:pct/10%10,2,3); x+=17; }
    numeral(x,15,pct<0?10:pct%10,2,3);
    x+=19;
    stroke(x,30,x+10,17,1,3);
    stroke(x,18,x,18,2,3);
    stroke(x+10,29,x+10,29,2,3);
    stroke(126,15,126,32,0,2);
    numeral(137,19,cv?cv/100:10,1,5);
    stroke(146,28,147,28,0,5);
    numeral(150,19,cv?cv/10%10:10,1,5);
    numeral(159,19,cv?cv%10:10,1,5);
    stroke(168,19,171,28,0,5);
    stroke(171,28,174,19,0,5);
}

static void prepare_badge(void)
{
    if (badge_age>=4) return;
    // 文字は電圧が変わったときだけ更新する。
    static int last_pct=-2,last_cv;
    int cv=(millivolts+5)/10;
    if (last_pct!=percent || last_cv!=cv) {
        build_badge(percent,cv);
        last_pct=percent;
        last_cv=cv;
    }
}

static void draw_badge(Band band)
{
    if (badge_age>=4) return;
    const uint16_t colors[]={0,0x0044,0x43d0,0xefff,slow?0xfd4c:0x4f9b,0x95fc};
    float fade=smooth(badge_age*6)*smooth((4-badge_age)*3);
    int alpha=(int)(fade*32+.5f);
    float oy=390+9*(1-fade);
    float cx=screen_x(239.5f,oy,rotation), cy=screen_y(239.5f,oy,rotation);
    float c=rotation.c,s=rotation.s;
    int dx=(int)(c*65536), dy=(int)(-s*65536);
    int rx=(int)(fabsf(c)*BW/2+fabsf(s)*BH/2)+2;
    int ry=(int)(fabsf(s)*BW/2+fabsf(c)*BH/2)+2;
    for (int y=(int)cy-ry;y<=(int)cy+ry;y++) {
        if (y<band.lo || y>=band.hi) continue;
        int left=(int)cx-rx, right=(int)cx+rx;
        // 細長い表示が斜めのときは短辺に収まる区間だけ調べる。
        if (fabsf(s)>.15f) {
            float mid=cx+c*(y-cy)/s, span=(BH/2+1)/fabsf(s);
            if (left<mid-span) left=(int)(mid-span);
            if (right>mid+span) right=(int)(mid+span)+1;
        }
        if (left<0) left=0;
        if (right>=W) right=W-1;
        int a=(int)((BW/2+c*(left-cx)+s*(y-cy))*65536);
        int b=(int)((BH/2-s*(left-cx)+c*(y-cy))*65536);
        for (int x=left;x<=right;x++,a+=dx,b+=dy) {
            if ((unsigned)a>=BW*65536 || (unsigned)b>=BH*65536) continue;
            int id=mask[b>>16][a>>16];
            if (!id) continue;
            uint16_t *dst=fb+y*W+x;
            int opacity=alpha;
            if (opacity==32) { *dst=colors[id]; continue; }
            uint32_t mixed=(unpack(*dst)*(32-opacity)+unpack(colors[id])*opacity)>>5;
            *dst=(mixed&0xf81f)|((mixed>>16)&0x7e0);
        }
    }
}

static void render_band(Band band)
{
    float t=fmod(swim_time,628.3185307179587);
    for (int i=0;i<active;i++) draw_jelly(i,band,t);
    draw_school(band);
    draw_badge(band);
}

#ifdef ESP_PLATFORM
static SemaphoreHandle_t copied, start_job, finished;
static ppa_client_handle_t scaler;
static Band lower;
static int lower_us;
static bool IRAM_ATTR on_copy(ppa_client_handle_t handle,ppa_event_data_t *event,void *arg)
{
    BaseType_t wake=pdFALSE;
    xSemaphoreGiveFromISR(copied,&wake);
    return wake==pdTRUE;
}
static void worker(void *arg)
{
    for (;;) {
        xSemaphoreTake(start_job,portMAX_DELAY);
        int64_t t=esp_timer_get_time();
        render_band(lower);
        lower_us=esp_timer_get_time()-t;
        xSemaphoreGive(finished);
    }
}
static void init_parallel(void)
{
    ppa_client_config_t cfg={.oper_type=PPA_OPERATION_SRM,.max_pending_trans_num=1};
    ESP_ERROR_CHECK(ppa_register_client(&cfg,&scaler));
    ppa_event_callbacks_t callbacks={.on_trans_done=on_copy};
    ESP_ERROR_CHECK(ppa_client_register_event_callbacks(scaler,&callbacks));
    copied=xSemaphoreCreateBinary();
    start_job=xSemaphoreCreateBinary();
    finished=xSemaphoreCreateBinary();
    assert(copied && start_job && finished);
    BaseType_t result=xTaskCreatePinnedToCore(worker,"lower",4096,NULL,3,NULL,1);
    assert(result==pdPASS);
}

static void start_light(uint16_t *dst,Rotation q)
{
    rotate_light(q);
    ppa_srm_oper_config_t task={
        .in={.buffer=bg,.pic_w=SIDE,.pic_h=SIDE,.block_w=SIDE,.block_h=SIDE,
             .srm_cm=PPA_SRM_COLOR_MODE_RGB565},
        .out={.buffer=dst,.buffer_size=W*W*2,.pic_w=W,.pic_h=W,
              .srm_cm=PPA_SRM_COLOR_MODE_RGB565},
        .scale_x=SCALE,.scale_y=SCALE,.mode=PPA_TRANS_MODE_NON_BLOCKING
    };
    ESP_ERROR_CHECK(ppa_do_scale_rotate_mirror(scaler,&task));
}
#endif

void reef_frame(uint16_t *frame,float dt)
{
    fb=frame;
    dt=fminf(.08f,dt);
    static Rotation prepared={1,0};
    rotation=prepared;
    prepared=next_rotation(dt);
#ifdef ESP_PLATFORM
    // 表示、描画、次回の背景転送の各面を循環させる。
    if (!scaler) {
        init_parallel();
        start_light(fb,rotation);
    }
    xSemaphoreTake(copied,portMAX_DELAY);
    ESP_ERROR_CHECK(esp_cache_msync(fb,W*W*2,ESP_CACHE_MSYNC_FLAG_DIR_M2C));
    start_light(corep4x_display_spare(),prepared);
#else
    rotate_light(rotation);
    for (int y=0;y<W;y++) for (int x=0;x<W;x++)
        fb[y*W+x]=bg[y/SCALE*SIDE+x/SCALE];
#endif
    time_s+=dt;
    if (badge_age<5) badge_age+=dt;
    swim_rate+=cap(dt*1.4f)*((slow?.125f:1.f)-swim_rate);
    swim_time+=dt*swim_rate;
    wave.age+=dt;
    advance(dt);
    prepare_badge();
    for (int i=0;i<active;i++) move_jelly(i,dt);
    static int offset=50;

    int split=(int)screen_y(jelly[N-1].x,jelly[N-1].y,rotation)+offset;
    if (split<32) split=32;
    if (split>W-32) split=W-32;
#ifdef ESP_PLATFORM
    int64_t ready=esp_timer_get_time();
    lower=(Band){split,W};
    xSemaphoreGive(start_job);
#else
    render_band((Band){split,W});
#endif
    render_band((Band){0,split});
#ifdef ESP_PLATFORM
    int64_t upper=esp_timer_get_time()-ready;
    xSemaphoreTake(finished,portMAX_DELAY);
    // 前フレームで時間のかかった側の行数を減らす。
    int delta=(lower_us-(int)upper)/260;
    offset+=delta>7?7:(delta< -7?-7:delta);
    if (offset>130) offset=130;
    if (offset< -130) offset=-130;
#endif
    Band all={0,W};
    float drift=fmod(time_s, 314.1592653589793);
    for (int i=0;i<320;i++) {
        dust[i].x+=dt*flow_x*dust[i].speed*8;
        if (dust[i].x<0) dust[i].x+=W;
        if (dust[i].x>=W) dust[i].x-=W;
        float x=dust[i].x+6*oscillate(drift*.58f+i);
        dust[i].y+=dt*dust[i].speed*(1-5*flow_y);
        if (dust[i].y<0) dust[i].y+=W;
        if(dust[i].y>=W) dust[i].y-=W;
        float y=W-dust[i].y;
        if (badge_age>=4 || fabsf(y-390)>34 || fabsf(x-240)>97)
            dot(all,screen_x(x,y,rotation),screen_y(x,y,rotation),dust[i].brightness,i%8==0);
    }
    if (wave.age<1.5f) {
        float f=wave.age/1.5f;
        float wx=screen_x(wave.x,wave.y,rotation), wy=screen_y(wave.x,wave.y,rotation);
        for (int j=0;j<2;j++) {
            float radius=(1-sq(1-f))*(j?91:66);
            for (int i=0;i<360;i++) {
                float a=i*.017453293f;
                dot(all,wx+radius*oscillate(1.5707963f+a),wy+radius*oscillate(a),
                    (1-f)*(j?96:43),j==0);
            }
        }
    }

}
