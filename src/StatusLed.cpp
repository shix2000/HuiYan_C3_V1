#include "StatusLed.h"
#include <Arduino.h>
namespace StatusLed {
namespace {
enum class Mode { Boot,Fault,Record,Pair,Disconnected,Calibrate,Mouse,Paused,Ready,Waiting };
struct Rgb {uint8_t r,g,b;};
constexpr uint8_t Brightness=26; // ~10% of 8-bit PWM; common cathode is active HIGH.
constexpr Mode choose(const Inputs& s){
  return s.fault?Mode::Fault:s.recording?Mode::Record:s.pairing?Mode::Pair:
    !s.connected?Mode::Disconnected:s.calibrating?Mode::Calibrate:s.mouse?Mode::Mouse:
    s.gesturePaused?Mode::Paused:s.gestureReady?Mode::Ready:Mode::Waiting;
}
constexpr bool ackAllowed(Mode m){
  return m==Mode::Ready || m==Mode::Waiting || m==Mode::Paused || m==Mode::Mouse;
}
constexpr uint8_t breathe(uint32_t ms){
  uint32_t phase=ms%2000;
  uint32_t triangle=phase<1000?phase:2000-phase;
  return uint8_t(4+(Brightness-4)*triangle/1000);
}
constexpr Rgb color(Mode mode,uint32_t elapsed,bool capturing){
  uint32_t p=elapsed%1600;
  uint8_t breath=breathe(elapsed);
  switch(mode){
    case Mode::Boot:return {Brightness,Brightness,Brightness};
    case Mode::Fault:return {uint8_t(p<600 && p%200<100?Brightness:0),0,0};
    case Mode::Record:return {uint8_t(capturing?breath:Brightness),0,uint8_t(capturing?breath:Brightness)};
    case Mode::Pair:return {0,0,uint8_t(elapsed%250<100?Brightness:0)};
    case Mode::Disconnected:return {0,0,uint8_t(elapsed%1000<100?Brightness:0)};
    case Mode::Calibrate:return {breath,breath,0};
    case Mode::Mouse:return {0,Brightness,Brightness};
    case Mode::Paused:{uint32_t phase=elapsed%2000;return {0,uint8_t(phase<80 || (phase>=180 && phase<260)?Brightness:0),0};}
    case Mode::Ready:return {0,Brightness,0};
    case Mode::Waiting:return {breath,uint8_t(breath/4),0}; // Orange: waiting for neutral / LOCKOUT.
    default:return {0,0,0};
  }
}
constexpr bool testPriority(){
  Inputs i{};i.connected=true;i.gestureReady=true;
  if(choose(i)!=Mode::Ready)return false;
  i.gesturePaused=true;if(choose(i)!=Mode::Paused)return false;
  i.mouse=true;if(choose(i)!=Mode::Mouse)return false;
  i.calibrating=true;if(choose(i)!=Mode::Calibrate)return false;
  i.connected=false;if(choose(i)!=Mode::Disconnected)return false;
  i.pairing=true;if(choose(i)!=Mode::Pair)return false;
  i.recording=true;if(choose(i)!=Mode::Record)return false;
  i.fault=true;return choose(i)==Mode::Fault;
}
static_assert(testPriority(),"LED state priority regression");
static_assert(color(Mode::Pair,99,false).b==26 && color(Mode::Pair,100,false).b==0,"Pair flash boundary");
static_assert(color(Mode::Disconnected,1000,false).b==26,"Disconnected period");
static_assert(color(Mode::Fault,0,false).r==26 && color(Mode::Fault,100,false).r==0 &&
  color(Mode::Fault,200,false).r==26 && color(Mode::Fault,400,false).r==26 &&
  color(Mode::Fault,600,false).r==0,"Three fault pulses followed by pause");
static_assert(color(Mode::Paused,180,false).g==26 && color(Mode::Paused,260,false).g==0,"Paused double flash");
static_assert(breathe(0)==4 && breathe(1000)==26 && breathe(2000)==4,"Breathing range");
static_assert(!ackAllowed(Mode::Calibrate) && !ackAllowed(Mode::Fault) && ackAllowed(Mode::Mouse),"Acknowledgement masking");
static_assert(uint32_t(uint32_t(29)-uint32_t(0xFFFFFFCD))==80,"Unsigned timer wrap");
uint32_t bootAt=0,modeAt=0,lastTick=0,ackAt=0;
bool initialized=false,ackPending=false;
bool attached[3]={false,false,false};
Mode current=Mode::Boot;
Rgb last{255,255,255};
void write(Rgb rgb){
  if(rgb.r==last.r && rgb.g==last.g && rgb.b==last.b)return;
  if(attached[0])ledcWrite(RedPin,rgb.r);
  if(attached[1])ledcWrite(GreenPin,rgb.g);
  if(attached[2])ledcWrite(BluePin,rgb.b);
  last=rgb;
}
}
bool begin(uint32_t now){
  if(initialized)return attached[0]&&attached[1]&&attached[2];
  bootAt=modeAt=lastTick=now;current=Mode::Boot;ackPending=false;
  const uint8_t pins[]={RedPin,GreenPin,BluePin};
  for(unsigned i=0;i<3;++i){
    pinMode(pins[i],OUTPUT);digitalWrite(pins[i],LOW);
    attached[i]=ledcAttach(pins[i],5000,8);
  }
  initialized=true;write(color(Mode::Boot,0,false));
  return attached[0]&&attached[1]&&attached[2];
}
void acknowledge(uint32_t now){ackPending=true;ackAt=now;}
void update(uint32_t now,const Inputs& inputs){
  if(!initialized)return;
  Mode desired=choose(inputs);
  if(!inputs.fault && now-bootAt<300)desired=Mode::Boot;
  bool changed=desired!=current;
  if(changed){current=desired;modeAt=now;}
  if(ackPending && (now-ackAt>=80 || !ackAllowed(current)))ackPending=false;
  if(!changed && now-lastTick<10)return; // 100Hz animation; no sleeps or busy waits.
  lastTick=now;
  Rgb rgb=ackPending?Rgb{Brightness,Brightness,Brightness}:color(current,now-modeAt,inputs.capturing);
  write(rgb);
}
}
