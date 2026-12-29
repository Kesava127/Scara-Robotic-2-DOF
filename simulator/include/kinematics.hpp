#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace scara {
constexpr double pi = 3.14159265358979323846;
constexpr double link = 100.0, base = 50.0;
constexpr double stepsPerDegree = 200.0 * 32.0 / 360.0;
constexpr double maxSpeed = 60.0, maxAccel = 120.0;
constexpr double maxStepRate = 700.0, maxStepAccel = 1800.0;
struct Vec { double x=0, y=0; };
inline Vec operator+(Vec a, Vec b) { return {a.x+b.x,a.y+b.y}; }
inline Vec operator-(Vec a, Vec b) { return {a.x-b.x,a.y-b.y}; }
inline Vec operator*(Vec a, double s) { return {a.x*s,a.y*s}; }
inline double norm(Vec a) { return std::hypot(a.x,a.y); }
inline double wrap(double a) { return std::remainder(a,360.0); }
inline double degrees(double a) { return a*180.0/pi; }
inline Vec elbow(int side, double angle) {
    double r=angle*pi/180.0;
    return {(side==0?0.0:base)+link*std::cos(r),link*std::sin(r)};
}
// Same coordinate origin and assembly branch as the Arduino firmware.
// The cosine-rule form avoids atan2(0, 0) in the firmware's half-angle
// expression at certain reachable coordinates.
inline bool inverse(Vec p, std::array<double,2>& angles) {
    double dl=std::hypot(p.x,p.y),dr=std::hypot(p.x-base,p.y);
    if(!std::isfinite(dl)||!std::isfinite(dr)||dl<1e-9||dr<1e-9||
       dl>2*link+1e-9||dr>2*link+1e-9) return false;
    angles={degrees(std::atan2(p.y,p.x)+std::acos(std::clamp(dl/(2*link),0.0,1.0))),
            degrees(std::atan2(p.y,p.x-base)-std::acos(std::clamp(dr/(2*link),0.0,1.0)))};
    for(double &v:angles) {
        if(!std::isfinite(v)) return false;
        v=std::fmod(v+360.0,360.0);
    }
    return true;
}
// Intersection of the two distal-link circles. Select the solution nearest
// the commanded position to retain the intended assembly mode.
inline bool forward(const std::array<double,2>& angles, Vec reference, Vec& p) {
    Vec a=elbow(0,angles[0]), b=elbow(1,angles[1]), delta=b-a;
    double d=norm(delta);
    if(d<1e-9 || d>2*link+1e-8) return false;
    Vec mid=(a+b)*0.5, off={-delta.y/d,delta.x/d};
    off=off*std::sqrt(std::max(0.0,link*link-d*d/4));
    Vec p1=mid+off,p2=mid-off;
    p=norm(p1-reference)<norm(p2-reference)?p1:p2;
    return true;
}
}
