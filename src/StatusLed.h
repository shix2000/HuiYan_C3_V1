#pragma once
#include <stdint.h>
namespace StatusLed {
// Four-pin common-cathode RGB: each anode needs its own series resistor.
constexpr uint8_t RedPin=0, GreenPin=1, BluePin=10;
struct Inputs {
  bool fault=false,recording=false,capturing=false,pairing=false,connected=false;
  bool calibrating=false,mouse=false,gesturePaused=false,gestureReady=false;
};
bool begin(uint32_t now);
void acknowledge(uint32_t now); // Only after a discrete HID press was successfully queued.
void update(uint32_t now,const Inputs& inputs);
}
