#pragma once
// ============================================================================
//  RadioNX · GTA RADIO
//  Планета плавно уезжает влево и приближается к карте США.
//  Все города мира гаснут, остаются три: Los Santos / Liberty City / Vice City.
// ============================================================================
struct GtaUsaCity{ const char* name; float lat,lon; int tz; };
static const GtaUsaCity GTA_USA[3]={
    {"LOS SANTOS",  34.05f,-118.24f,-480},
    {"LIBERTY CITY",40.71f, -74.01f,-300},
    {"VICE CITY",   25.76f, -80.19f,-300}
};
// порядок GTA_GAMES: 5, 4, sa, vc, vcs, lcs, 3, 6
static const int GTA_GAME_CITY[GTA_NG]={2,0,1,0,2,2,1,1};
struct GtaCityDef{ const char* city; float lat,lon; int tz; int dot; };
static GtaCityDef gtaCity(int gi){
    int d=GTA_GAME_CITY[(gi<0||gi>=GTA_NG)?0:gi];
    const GtaUsaCity& c=GTA_USA[d];
    GtaCityDef r; r.city=c.name; r.lat=c.lat; r.lon=c.lon; r.tz=c.tz; r.dot=d;
    return r;
}
static bool gtaDstUS(int mon,int mday,int wday){
    if(mon<2||mon>10)return false;
    if(mon>2&&mon<10)return true;
    int w1=((wday-(mday-1)%7)%7+7)%7;
    if(mon==2){ int secondSun=8+((7-w1)%7); return mday>=secondSun; }
    int firstSun=1+((7-w1)%7); return mday<firstSun;
}
static int gtaCityTzMin(int gi){
    tm g=tmUtc(time(nullptr));
    return gtaCity(gi).tz+(gtaDstUS(g.tm_mon,g.tm_mday,g.tm_wday)?60:0);
}
struct GtaWorld{
    static constexpr float CX=392.f, CY=364.f, RR=350.f;
    static constexpr float USA_LAT=39.f, USA_LON=-98.f;
    float yaw=0.f,pitch=.38f,R=980.f,cx=640.f,cy=1450.f;
    float yaw0=0.f,pitch0=.38f;
    float mLat=39.f,mLon=-98.f;
    float mix=0.f,view=0.f,prog=0.f,T=0.f,enterT=0.f;
    int gi=0,dot=0;
    bool wasMode=false;
    void init(SDL_Renderer* r){ (void)r; mLat=GTA_USA[0].lat; mLon=GTA_USA[0].lon; }
    void destroy(){ wasMode=false; prog=0.f; enterT=0.f; }
    bool cityScreen(const Globe& g,int i,Vec2& out) const {
        if(i<0||i>2)return false;
        Vec3 q=g.rotVec(ll2v(GTA_USA[i].lon,GTA_USA[i].lat));
        if(q.z<=.02f)return false;
        out=g.proj(q);
        if(out.x<-80.f||out.x>(float)W+80.f||out.y<-60.f||out.y>(float)H+60.f)return false;
        return true;
    }
    void update(float dt,float rawMix,float v,int game,bool mode,Globe& g){
        T+=dt;
        gi=(game<0||game>=GTA_NG)?0:game;
        dot=GTA_GAME_CITY[gi];
        mix=rawMix; view=v;
        if(mode&&!wasMode){
            enterT=0.f;
            yaw=g.yaw; pitch=g.pitch; R=g.R; cx=g.center.x; cy=g.center.y;
            yaw0=g.yaw; pitch0=g.pitch;
            mLat=GTA_USA[dot].lat; mLon=GTA_USA[dot].lon;
        }
        wasMode=mode;
        if(mode)enterT+=dt;
        if(rawMix<=.04f){
            yaw=g.yaw; pitch=g.pitch; R=g.R; cx=g.center.x; cy=g.center.y;
            yaw0=g.yaw; pitch0=g.pitch; prog=0.f;
            g.locked=false; g.dotFade=1.f;
            return;
        }
        float p=easeOut(clampf((rawMix-.04f)/.96f,0.f,1.f));
        prog=p;
        float tCx=lerpf(Globe::HOME_CX,CX,p);
        float tCy=lerpf(Globe::HOME_CY,CY,p);
        float tR =lerpf(Globe::HOME_R ,RR,p);
        float tYaw=yaw0+wrapPi(-USA_LON*DEG-yaw0)*p+sinf(T*.11f)*.010f*p;
        float tPitch=lerpf(pitch0,USA_LAT*DEG,p)+sinf(T*.083f)*.006f*p;
        float k=1-powf(.0025f,dt);
        yaw+=wrapPi(tYaw-yaw)*k;
        pitch=lerpf(pitch,tPitch,k);
        R=lerpf(R,tR,k); cx=lerpf(cx,tCx,k); cy=lerpf(cy,tCy,k);
        float mk=1-powf(.004f,dt);
        mLat=lerpf(mLat,GTA_USA[dot].lat,mk);
        mLon=lerpf(mLon,GTA_USA[dot].lon,mk);
        g.locked=true; g.flying=false; g.yawV=0.f; g.pitchV=0.f;
        g.yaw=yaw; g.pitch=pitch; g.R=R; g.targetR=R;
        g.center.x=cx; g.center.y=cy;
        g.dotFade=1.f-clampf(p/.42f,0.f,1.f);
    }
    void drawCities(SDL_Renderer* r,Batch& b,Globe& g,float t,float A,int sel,SDL_Color acc){
        if(A<.02f)return;
        for(int i=0;i<3;i++){
            Vec2 s; if(!cityScreen(g,i,s))continue;
            bool on=(i==sel);
            b.ring(s.x,s.y,5.5f,1.2f,alpha(on?Pal::dim:Pal::faint,(int)((on?150:110)*A)),12);
            b.circle(s.x,s.y,2.f,alpha(Pal::dim,(int)(180*A)),8);
        }
        Vec3 q=g.rotVec(ll2v(mLon,mLat));
        if(q.z>.02f){
            Vec2 s=g.proj(q);
            if(s.x>-80.f&&s.x<(float)W+80.f&&s.y>-60.f&&s.y<(float)H+60.f){
                float pl=.5f+.5f*sinf(t*1.15f);
                b.gradCircle(s.x,s.y,22.f+5.f*pl,alpha(acc,(int)(44*A)),alpha(acc,0),20);
                b.ring(s.x,s.y,12.f+3.f*pl,1.5f,alpha(acc,(int)(155*A)),22);
                b.ring(s.x,s.y,7.f,1.6f,alpha(Pal::text,(int)(195*A)),16);
                b.circle(s.x,s.y,3.2f,alpha(Pal::text,(int)(245*A)),10);
            }
        }
        b.flush(r);
    }
};