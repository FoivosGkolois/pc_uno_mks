#pragma once
#include "Arduino.h"
class TwoWire { public: TwoWire(int=0){}; void begin(int,int,uint32_t){}; void beginTransmission(uint8_t){}; void write(uint8_t){}; int endTransmission(bool=true){return 0;} int requestFrom(int,int){return 1;} int read(){return 0x33;} };
