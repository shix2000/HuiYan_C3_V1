#pragma once
#include <stdint.h>

namespace Gesture {
// A bounded, allocation-free window for the existing ~50Hz IMU stream.
// Absolute acceleration limits are checked by the caller; this checks variation.
struct StabilityWindow {
  struct Point { uint32_t t; float norm,x,y,z; };
  Point points[32]{};
  unsigned count=0;
  uint32_t spanMs=0;
  float spread=0;
  bool full=false, magnitudeStable=false, poseStable=false;
  static constexpr float PoseCos=0.992546152f; // 7 degrees.
  constexpr void clear(){count=0;spanMs=0;spread=0;full=magnitudeStable=poseStable=false;}
  constexpr void add(uint32_t now,float norm,float x,float y,float z){
    unsigned keep=0;
    for(unsigned i=0;i<count;++i)
      if(uint32_t(now-points[i].t)<=250)points[keep++]=points[i];
    count=keep;
    if(count==32){for(unsigned i=1;i<count;++i)points[i-1]=points[i];--count;}
    points[count++]={now,norm,x,y,z};
    float lo=norm,hi=norm;poseStable=true;
    for(unsigned i=0;i<count;++i){
      const auto& q=points[i];
      if(q.norm<lo)lo=q.norm;
      if(q.norm>hi)hi=q.norm;
      if(q.x*x+q.y*y+q.z*z<PoseCos)poseStable=false;
    }
    spanMs=uint32_t(now-points[0].t);spread=hi-lo;
    full=spanMs>=200 && count>=8;
    magnitudeStable=spread<=1.0f; // m/s2 peak-to-peak, not variance.
  }
  constexpr bool stable()const{return full && magnitudeStable && poseStable;}
};

// Compile-time behavioral fixtures: biased-but-steady acceleration must pass;
// magnitude/pose changes, missing history and timer wrap are checked separately.
constexpr bool stabilityFixtures(){
  StabilityWindow w;
  for(unsigned t=0;t<=180;t+=20)w.add(t,11.0f,0,0,1);
  if(w.full)return false;
  w.add(200,11.05f,0,0,1);if(!w.stable())return false;
  w.add(220,11.9f,0,0,1);if(!w.stable())return false;
  w.add(240,12.2f,0,0,1);if(w.magnitudeStable)return false;
  w.clear();for(unsigned t=0;t<=200;t+=20)w.add(t,11,0,0,1);
  w.add(220,11,0.104528463f,0,0.994521895f);if(!w.stable())return false;
  w.add(240,11,0.173648178f,0,0.984807753f);if(w.poseStable)return false;
  w.add(600,11,0,0,1);if(w.full)return false;
  w.clear();for(unsigned t=0;t<=200;t+=20)w.add(0xFFFFFF80u+t,11,0,0,1);
  return w.stable();
}
static_assert(stabilityFixtures(),"Short-term acceleration stability regression");
}
