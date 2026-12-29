#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "kinematics.hpp"

using namespace scara;
namespace {
struct V3 { double x,y,z; };
double dot(V3 a,V3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
struct Face { std::vector<V3> points; COLORREF color; double depth; };
struct Button { RECT rect; const wchar_t* label; int id; };
HWND windowHandle;
HDC dc;
HFONT font, smallFont, titleFont, monoFont;
int width=1100,height=740,viewWidth=800,viewHeight=650;
double yaw=0.38,elev=0.82,zoom=1;
bool paused=false,trailOn=true,gridOn=true,orbiting=false;
POINT lastMouse{};
std::array<bool,256> keys{};
std::vector<Button> buttons;
std::vector<Face> faces;
std::vector<Vec> trail;
Vec pos{50,100}, velocity{}, goal{50,100}, actual{50,100};
std::array<double,2> homeAngles{}, jointAngles{};
std::array<long,2> steps{}, goals{};
double stepRate=0, stepCredit=0, speed=30, demoTime=0, accumulator=0;
int demo=0; // 0 manual, 1 circle, 2 line, 3 rectangle
bool hasGoal=false, blocked=false;
bool explainer=false;
double playhead=0;
ULONGLONG lastTick;
V3 rightV{},upV{},eyeV{};
COLORREF bg=RGB(11,17,27), panel=RGB(20,29,43), border=RGB(44,60,79);
COLORREF ink=RGB(228,237,247), muted=RGB(148,166,187), cyan=RGB(56,189,248);
COLORREF green=RGB(52,211,153), amber=RGB(251,191,36);

bool inBounds(Vec p){return p.x>=-100&&p.x<=200&&p.y>=5&&p.y<=195;}
bool reachable(Vec p){std::array<double,2> a; return inBounds(p)&&inverse(p,a);}
double approach(double a,double b,double d){return a+std::clamp(b-a,-d,d);}
void reset(){
    pos=goal=actual={50,100}; velocity={}; steps={0,0}; goals={0,0};
    inverse(pos,homeAngles); jointAngles=homeAngles;
    stepRate=stepCredit=demoTime=accumulator=0; demo=0; hasGoal=blocked=false;
    explainer=false;playhead=0;
    trail.clear();
}
// The guided sequence can be scrubbed in either direction without accumulating
// simulation state. Its dimensions and origin match the firmware.
void guidePose(){
    Vec p{25,145};
    if(playhead>=20 && playhead<26){
        double k=std::clamp((playhead-20)/6,0.0,1.0);k=k*k*(3-2*k);
        p=p+Vec{45,-15}*k;
    } else if(playhead>=26){
        double a=std::atan2(30.0,20.0)+(playhead-26)*2*pi/4;
        double r=std::hypot(20.0,30.0);
        p={50+r*std::cos(a),100+r*std::sin(a)};
    }
    std::array<double,2> a;
    if(inverse(p,a)){pos=actual=p;jointAngles=a;}
    velocity={};hasGoal=playhead>=11;
    goal=playhead<20?Vec{70,130}:p;
}
void leaveGuide(){
    if(!explainer)return;
    explainer=false;
    for(int i=0;i<2;i++)steps[i]=goals[i]=std::lround(wrap(jointAngles[i]-homeAngles[i])*stepsPerDegree);
    stepRate=stepCredit=0;velocity={};hasGoal=false;
}
Vec demoPoint(double t){
    if(demo==1){double a=t*0.6;return {50+32*std::sin(a),100+25*std::cos(a)};}
    if(demo==2){return {50+40*std::sin(t*0.65),100+25*std::sin(t*0.65)};}
    double u=std::fmod(t*0.23,4.0); int side=(int)u; double f=u-side;
    switch(side){
    case 0:return {20+60*f,75};
    case 1:return {80,75+50*f};
    case 2:return {80-60*f,125};
    default:return {20,125-50*f};
    }
}
void tick(double dt){
    Vec request{};
    Vec manual{double(keys['D']||keys[VK_RIGHT])-double(keys['A']||keys[VK_LEFT]),
               double(keys['W']||keys[VK_UP])-double(keys['S']||keys[VK_DOWN])};
    if(norm(manual)>0){demo=0;hasGoal=false;request=manual*(speed/norm(manual));}
    else {
        if(demo){demoTime+=dt;goal=demoPoint(demoTime);hasGoal=true;}
        if(hasGoal){
            Vec d=goal-pos; double n=norm(d);
            if(n>0.1)request=d*(std::min({speed,n/dt,std::sqrt(2*maxAccel*n)})/n);
            else if(!demo)hasGoal=false;
        }
    }
    Vec dv=request-velocity; double mag=norm(dv);
    velocity=velocity+(mag>maxAccel*dt?dv*(maxAccel*dt/mag):dv);
    blocked=false;
    if(std::max(std::labs(goals[0]-steps[0]),std::labs(goals[1]-steps[1]))<=40){
        Vec next=pos+velocity*dt;
        next.x=std::clamp(next.x,-100.0,200.0);next.y=std::clamp(next.y,5.0,195.0);
        std::array<double,2> a;
        if(!inverse(next,a)){
            double lo=0,hi=1;
            for(int i=0;i<12;i++){double f=(lo+hi)/2;
                if(inverse(pos+(next-pos)*f,a))lo=f;else hi=f;}
            next=pos+(next-pos)*lo;blocked=true;
        }
        if(inverse(next,a)){
            pos=next;
            for(int i=0;i<2;i++)goals[i]=std::lround(wrap(a[i]-homeAngles[i])*stepsPerDegree);
        }
        if(blocked)velocity={};
    }
    bool moving=steps!=goals;
    stepRate=approach(stepRate,moving?maxStepRate:0,maxStepAccel*dt);
    if(moving){
        stepCredit+=stepRate*dt;
        int count=(int)stepCredit;stepCredit-=count;
        for(int k=0;k<count;k++){
            // DDA toward the current goal, with one pulse per axis per tick.
            long d0=goals[0]-steps[0],d1=goals[1]-steps[1];
            long major=std::max(std::labs(d0),std::labs(d1));
            if(!major)break;
            if(d0 && std::labs(d0)*2>=major)steps[0]+=(d0>0?1:-1);
            if(d1 && std::labs(d1)*2>=major)steps[1]+=(d1>0?1:-1);
        }
    } else stepCredit=0;
    for(int i=0;i<2;i++)jointAngles[i]=homeAngles[i]+steps[i]/stepsPerDegree;
    Vec fk;if(forward(jointAngles,pos,fk))actual=fk;
    if(trailOn && (trail.empty()||norm(actual-trail.back())>0.7)){
        trail.push_back(actual);
        if(trail.size()>1200)trail.erase(trail.begin(),trail.begin()+200);
    }
}
void fill(RECT r,COLORREF c){HBRUSH b=CreateSolidBrush(c);FillRect(dc,&r,b);DeleteObject(b);}
void text(int x,int y,const std::wstring& s,COLORREF c,HFONT f){
    SetTextColor(dc,c);SetBkMode(dc,TRANSPARENT);HGDIOBJ old=SelectObject(dc,f);
    TextOutW(dc,x,y,s.c_str(),(int)s.size());SelectObject(dc,old);
}
std::wstring fmt(const wchar_t* pattern,double a,double b=0){
    wchar_t buf[160];swprintf(buf,160,pattern,a,b);return buf;
}
void line2(POINT a,POINT b,COLORREF color,int thick=1){
    HPEN pen=CreatePen(PS_SOLID,thick,color);HGDIOBJ old=SelectObject(dc,pen);
    MoveToEx(dc,a.x,a.y,nullptr);LineTo(dc,b.x,b.y);SelectObject(dc,old);DeleteObject(pen);
}
double scale(){return std::min(viewWidth/330.0,viewHeight/280.0)*zoom;}
POINT project(V3 p){
    V3 d{p.x-25,p.y-95,p.z};
    return {(LONG)std::lround(viewWidth*0.5+dot(d,rightV)*scale()),
            (LONG)std::lround(viewHeight*0.52-dot(d,upV)*scale())};
}
V3 world(Vec p,double z){return {p.x,p.y,z};}
void line3(V3 a,V3 b,COLORREF c,int w=1){line2(project(a),project(b),c,w);}
Vec unproject(int x,int y){
    double u=(x-viewWidth*0.5)/scale(),v=(viewHeight*0.52-y)/scale();
    // Invert the orthographic projection on the XY plane.
    double dx=rightV.x*u-std::sin(yaw)*v/std::sin(elev);
    double dy=rightV.y*u+std::cos(yaw)*v/std::sin(elev);
    return {25+dx,95+dy};
}
COLORREF shade(COLORREF c,double f){
    return RGB((int)std::clamp(GetRValue(c)*f,0.0,255.0),
               (int)std::clamp(GetGValue(c)*f,0.0,255.0),
               (int)std::clamp(GetBValue(c)*f,0.0,255.0));
}
void face(std::vector<V3> pts,COLORREF c){
    double d=0;for(auto p:pts)d+=dot(p,eyeV);
    double depth=d/(double)pts.size();
    faces.push_back({std::move(pts),c,depth});
}
// Build an extruded capsule from a planar segment.
void capsule(Vec a,Vec b,double radius,double bottom,double top,COLORREF color){
    double angle=std::atan2(b.y-a.y,b.x-a.x);
    std::vector<Vec> rim;
    for(int i=0;i<=10;i++){double q=angle-pi/2+pi*i/10;
        rim.push_back({b.x+radius*std::cos(q),b.y+radius*std::sin(q)});}
    for(int i=0;i<=10;i++){double q=angle+pi/2+pi*i/10;
        rim.push_back({a.x+radius*std::cos(q),a.y+radius*std::sin(q)});}
    std::vector<V3> cap;
    for(size_t i=0;i<rim.size();i++){
        Vec p=rim[i],q=rim[(i+1)%rim.size()];
        double side=0.62+0.12*std::cos(std::atan2(q.y-p.y,q.x-p.x));
        face({world(p,bottom),world(q,bottom),world(q,top),world(p,top)},shade(color,side));
        cap.push_back(world(p,top));
    }
    face(std::move(cap),color);
}
void cylinder(Vec p,double r,double bottom,double top,COLORREF c){
    capsule(p,p,r,bottom,top,c);
}
void drawFaces(){
    std::sort(faces.begin(),faces.end(),[](const Face&a,const Face&b){return a.depth<b.depth;});
    for(const auto& f:faces){
        std::vector<POINT> pts;for(auto p:f.points)pts.push_back(project(p));
        HBRUSH brush=CreateSolidBrush(f.color);HPEN pen=CreatePen(PS_SOLID,1,shade(f.color,0.78));
        HGDIOBJ ob=SelectObject(dc,brush),op=SelectObject(dc,pen);
        Polygon(dc,pts.data(),(int)pts.size());
        SelectObject(dc,ob);SelectObject(dc,op);DeleteObject(brush);DeleteObject(pen);
    }
    faces.clear();
}
void ring(Vec p,double r,double z,COLORREF c){
    POINT last=project(world({p.x+r,p.y},z));
    for(int i=1;i<=48;i++){
        double a=2*pi*i/48;POINT next=project(world({p.x+r*std::cos(a),p.y+r*std::sin(a)},z));
        line2(last,next,c,2);last=next;
    }
}
void button(int id,const wchar_t* label,int x,int y,int w,int h,bool active=false){
    RECT r{x,y,x+w,y+h};buttons.push_back({r,label,id});
    fill(r,active?RGB(14,83,116):RGB(30,43,60));
    line2({r.left,r.bottom-1},{r.right,r.bottom-1},active?cyan:border);
    text(x+10,y+7,label,active?cyan:ink,font);
}
void render(){
    RECT client;GetClientRect(windowHandle,&client);
    width=client.right;height=client.bottom;
    int side=std::clamp(width/4,245,315);
    viewWidth=std::max(1,width-side);viewHeight=std::max(1,height-44);
    fill(client,bg);
    rightV={std::cos(yaw),std::sin(yaw),0};
    upV={-std::sin(yaw)*std::sin(elev),std::cos(yaw)*std::sin(elev),std::cos(elev)};
    eyeV={std::sin(yaw)*std::cos(elev),-std::cos(yaw)*std::cos(elev),std::sin(elev)};
    int saved=SaveDC(dc);IntersectClipRect(dc,0,0,viewWidth,viewHeight);
    if(gridOn){
        for(int x=-200;x<=250;x+=10)line3({(double)x,-80,0},{(double)x,260,0},x%50==0?border:RGB(24,36,51));
        for(int y=-80;y<=260;y+=10)line3({-200,(double)y,0},{250,(double)y,0},y%50==0?border:RGB(24,36,51));
        line3({-120,0,0},{210,0,0},RGB(157,77,75),2);
        line3({0,-45,0},{0,220,0},RGB(48,119,97),2);
        V3 corners[]={{-100,5,0},{200,5,0},{200,195,0},{-100,195,0}};
        for(int i=0;i<4;i++)line3(corners[i],corners[(i+1)%4],RGB(60,105,132),2);
    }
    if(trailOn)for(size_t i=1;i<trail.size();i++)line3(world(trail[i-1],0.8),world(trail[i],0.8),green,2);
    if(explainer && trailOn && playhead>26){
        auto circlePoint=[](double t){
            double a=std::atan2(30.0,20.0)+t*2*pi/4;
            double r=std::hypot(20.0,30.0);
            return Vec{50+r*std::cos(a),100+r*std::sin(a)};
        };
        Vec previous=circlePoint(0);
        for(int i=1;i<=120;i++){
            double t=std::min(playhead-26,4.0*i/120);
            Vec next=circlePoint(t);
            line3(world(previous,0.8),world(next,0.8),green,2);
            previous=next;
            if(t>=playhead-26)break;
        }
    }
    if(hasGoal){ring(goal,4,0.8,amber);line3(world(goal,0),world(goal,8),amber,2);}
    if(explainer && playhead>=11 && playhead<20){
        line3({0,0,26},world(goal,1),cyan,2);
        line3({base,0,26},world(goal,1),cyan,2);
    }
    Vec baseL{0,0},baseR{base,0};
    capsule({-10,0},{60,0},13,1,10,RGB(85,104,126));
    for(Vec b:{baseL,baseR}){
        cylinder(b,10,10,18,RGB(43,55,72));cylinder(b,4,18,24,RGB(178,193,208));
    }
    Vec e0=elbow(0,jointAngles[0]),e1=elbow(1,jointAngles[1]);
    capsule(baseL,e0,5.5,21,25,RGB(209,224,236));
    capsule(baseR,e1,5.5,21,25,RGB(116,151,181));
    capsule(e0,actual,4.8,15,19,RGB(139,169,193));
    capsule(e1,actual,4.8,11,15,RGB(112,144,171));
    for(Vec e:{e0,e1}){cylinder(e,5,18,26,RGB(74,94,115));cylinder(e,2,26,27,RGB(197,211,224));}
    cylinder(actual,6,10,21,RGB(26,150,193));cylinder(actual,3,21,23,cyan);
    drawFaces();
    ring(actual,4,0.9,cyan);
    POINT bl=project({0,0,28}),br=project({base,0,28});
    text(bl.x-30,bl.y-24,L"M1",cyan,smallFont);text(br.x+10,br.y-24,L"M2",cyan,smallFont);
    text(20,15,L"FIVE-BAR SCARA",cyan,smallFont);
    text(20,34,L"Motion workspace",ink,titleFont);
    if(explainer){
        const wchar_t* beat=playhead<5?L"01  /  Cartesian target":
            playhead<11?L"02  /  Robot geometry":
            playhead<20?L"03  /  Inverse kinematics":
            playhead<26?L"04  /  Motor movement":L"05  /  Circular path";
        text(20,65,beat,cyan,font);
        text(20,88,fmt(L"Target  (%.1f, %.1f) mm",goal.x,goal.y),muted,smallFont);
        const wchar_t* caption=playhead<5?L"A Cartesian target defines the desired end-effector position.":
            playhead<11?L"Two motors and four 100 mm links form the five-bar mechanism.":
            playhead<20?L"Inverse kinematics uses the target distances to solve both motor angles.":
            playhead<26?L"The two driven links move together toward the target.":
            L"The end effector follows a circular path.";
        RECT card{15,viewHeight-63,viewWidth-15,viewHeight-12};
        fill(card,panel);text(27,viewHeight-52,caption,ink,font);
        text(27,viewHeight-32,L"Guided sequence  /  30 seconds",muted,smallFont);
    }
    RestoreDC(dc,saved);
    fill({0,viewHeight,viewWidth,height},panel);
    if(explainer){
        text(12,viewHeight+11,fmt(L"%04.1fs",playhead),cyan,smallFont);
        RECT track{75,viewHeight+17,viewWidth-18,viewHeight+24};fill(track,border);
        RECT progress=track;progress.right=track.left+(LONG)((track.right-track.left)*playhead/30);
        fill(progress,cyan);
    } else text(14,viewHeight+11,L"Click: target   |   Right drag: orbit   |   Wheel: zoom",muted,smallFont);
    fill({viewWidth,0,width,height},panel);
    line2({viewWidth,0},{viewWidth,height},border);
    buttons.clear();int x=viewWidth+16,w=width-x-16,y=17;
    text(x,y,L"SCARA SIMULATOR",cyan,smallFont);y+=23;
    text(x,y,paused?L"Paused":blocked?L"Motion limited":L"Running",paused?amber:green,titleFont);y+=39;
    text(x,y,L"POSITION  /  mm",muted,smallFont);y+=21;
    text(x,y,fmt(L"X  %7.2f",actual.x),ink,monoFont);y+=23;
    text(x,y,fmt(L"Y  %7.2f",actual.y),ink,monoFont);y+=30;
    text(x,y,L"JOINTS  /  degrees",muted,smallFont);y+=20;
    text(x,y,fmt(L"M1 %7.2f",jointAngles[0]),ink,monoFont);y+=22;
    text(x,y,fmt(L"M2 %7.2f",jointAngles[1]),ink,monoFont);y+=29;
    text(x,y,fmt(L"Speed  %.0f mm/s",speed),muted,font);y+=24;
    button(1,paused?L"Resume":L"Pause",x,y,w/2-3,30,paused);
    button(2,L"Home",x+w/2+3,y,w-w/2-3,30);y+=37;
    button(3,L"Speed -",x,y,w/2-3,30);button(4,L"Speed +",x+w/2+3,y,w-w/2-3,30);y+=40;
    text(x,y,L"PATH DEMOS",muted,smallFont);y+=20;
    button(5,L"Circle",x,y,w/2-3,30,demo==1);button(6,L"Line",x+w/2+3,y,w-w/2-3,30,demo==2);y+=35;
    button(7,L"Rectangle",x,y,w/2-3,30,demo==3);button(8,L"Manual",x+w/2+3,y,w-w/2-3,30,!demo);y+=39;
    button(9,trailOn?L"Trail: on":L"Trail: off",x,y,w/2-3,30);
    button(10,gridOn?L"Grid: on":L"Grid: off",x+w/2+3,y,w-w/2-3,30);y+=38;
    button(11,explainer?L"Exit explainer":L"30s IK explainer",x,y,w,30,explainer);y+=37;
    text(x,y,L"WASD / arrows: move",muted,smallFont);
}
void action(int id){
    if(id>=5 && id<=8)leaveGuide();
    switch(id){
    case 1:if(explainer&&playhead>=30){playhead=0;guidePose();}paused=!paused;break;
    case 2:reset();paused=false;break;
    case 3:speed=std::max(5.0,speed-5);break;
    case 4:speed=std::min(maxSpeed,speed+5);break;
    case 5:case 6:case 7:demo=id-4;demoTime=0;hasGoal=true;paused=false;break;
    case 8:demo=0;hasGoal=false;velocity={};break;
    case 9:trailOn=!trailOn;if(!trailOn)trail.clear();break;
    case 10:gridOn=!gridOn;break;
    case 11:
        if(explainer){reset();}
        else {explainer=true;playhead=0;paused=false;demo=0;trail.clear();guidePose();}
        break;
    }
}
LRESULT CALLBACK wndProc(HWND h,UINT msg,WPARAM wp,LPARAM lp){
    switch(msg){
    case WM_CREATE:
        font=CreateFontW(16,0,0,0,FW_MEDIUM,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");
        smallFont=CreateFontW(13,0,0,0,FW_NORMAL,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");
        titleFont=CreateFontW(24,0,0,0,FW_SEMIBOLD,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");
        monoFont=CreateFontW(17,0,0,0,FW_NORMAL,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,FIXED_PITCH,L"Consolas");
        reset();lastTick=GetTickCount64();SetTimer(h,1,16,nullptr);return 0;
    case WM_TIMER:{
        ULONGLONG now=GetTickCount64();double dt=std::min(0.1,(now-lastTick)/1000.0);lastTick=now;
        if(!paused && explainer){
            playhead=std::min(30.0,playhead+dt);guidePose();if(playhead>=30)paused=true;
        } else if(!paused){accumulator+=dt;while(accumulator>=0.005){tick(0.005);accumulator-=0.005;}}
        InvalidateRect(h,nullptr,FALSE);return 0;}
    case WM_ERASEBKGND:return 1;
    case WM_PAINT:{
        PAINTSTRUCT ps;HDC screen=BeginPaint(h,&ps);RECT r;GetClientRect(h,&r);
        HDC mem=CreateCompatibleDC(screen);HBITMAP bmp=CreateCompatibleBitmap(screen,std::max(1L,r.right),std::max(1L,r.bottom));
        HGDIOBJ old=SelectObject(mem,bmp);dc=mem;render();BitBlt(screen,0,0,r.right,r.bottom,mem,0,0,SRCCOPY);
        SelectObject(mem,old);DeleteObject(bmp);DeleteDC(mem);EndPaint(h,&ps);return 0;}
    case WM_LBUTTONDOWN:{
        POINT p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
        for(auto b:buttons)if(PtInRect(&b.rect,p)){action(b.id);return 0;}
        if(explainer && p.x>=75 && p.x<viewWidth && p.y>=viewHeight){
            playhead=std::clamp(30.0*(p.x-75)/std::max(1,viewWidth-93),0.0,30.0);
            paused=true;guidePose();return 0;
        }
        if(p.x<viewWidth&&p.y<viewHeight){
            Vec target=unproject(p.x,p.y);
            if(reachable(target)){leaveGuide();goal=target;hasGoal=true;demo=0;paused=false;blocked=false;}
            else blocked=true;
        }return 0;}
    case WM_RBUTTONDOWN:orbiting=true;lastMouse={GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};SetCapture(h);return 0;
    case WM_MOUSEMOVE:if(orbiting){POINT p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
        yaw+=(p.x-lastMouse.x)*0.008;elev=std::clamp(elev+(p.y-lastMouse.y)*0.008,0.25,1.48);lastMouse=p;}return 0;
    case WM_RBUTTONUP:orbiting=false;ReleaseCapture();return 0;
    case WM_CAPTURECHANGED:orbiting=false;return 0;
    case WM_MOUSEWHEEL:zoom=std::clamp(zoom*std::pow(1.1,GET_WHEEL_DELTA_WPARAM(wp)/120.0),0.55,2.0);return 0;
    case WM_KEYDOWN:
        if(wp<keys.size())keys[wp]=true;
        if(explainer && (wp=='W'||wp=='A'||wp=='S'||wp=='D'||wp==VK_UP||wp==VK_DOWN||wp==VK_LEFT||wp==VK_RIGHT)){
            leaveGuide();paused=false;hasGoal=false;
        }
        if(!(lp&(1LL<<30))){if(wp==VK_SPACE)action(1);if(wp=='H')action(2);if(wp=='1')action(5);if(wp=='2')action(6);if(wp=='3')action(7);if(wp==VK_ESCAPE)action(8);}
        return 0;
    case WM_KEYUP:if(wp<keys.size())keys[wp]=false;return 0;
    case WM_KILLFOCUS:keys.fill(false);orbiting=false;return 0;
    case WM_DESTROY:KillTimer(h,1);DeleteObject(font);DeleteObject(smallFont);DeleteObject(titleFont);DeleteObject(monoFont);PostQuitMessage(0);return 0;
    default:return DefWindowProcW(h,msg,wp,lp);
    }
}
}
int WINAPI wWinMain(HINSTANCE instance,HINSTANCE, PWSTR, int show){
    WNDCLASSW wc{};wc.lpfnWndProc=wndProc;wc.hInstance=instance;wc.lpszClassName=L"ScaraSimulator";
    wc.hCursor=LoadCursor(nullptr,IDC_ARROW);RegisterClassW(&wc);
    windowHandle=CreateWindowExW(0,wc.lpszClassName,L"Five-Bar SCARA Simulator",WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,CW_USEDEFAULT,1150,760,nullptr,nullptr,instance,nullptr);
    if(!windowHandle)return 1;
    ShowWindow(windowHandle,show);UpdateWindow(windowHandle);
    MSG msg;while(GetMessageW(&msg,nullptr,0,0)>0){TranslateMessage(&msg);DispatchMessageW(&msg);}
    return (int)msg.wParam;
}
