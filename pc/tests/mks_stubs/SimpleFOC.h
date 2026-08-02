#pragma once
#include "Arduino.h"
#include "Wire.h"
constexpr int AS5600_I2C=0;
constexpr float NOT_SET=-12345.0f;
enum class MotionControlType { torque };
enum class TorqueControlType { voltage, foc_current };
enum class FOCModulationType { SinePWM, SpaceVectorPWM };
enum class Direction { CW=-1, CCW=1 };
struct DQ { float d=0,q=0; };
struct PID { float P=0,I=0,D=0,limit=0,output_ramp=0; void reset(){} };
struct LPF { float Tf=0; };
class MagneticSensorI2C { public: MagneticSensorI2C(int){}; void init(TwoWire*){}; void update(){}; };
class BLDCDriver3PWM { public: BLDCDriver3PWM(int,int,int,int){}; float voltage_power_supply=0, voltage_limit=0; int init(){return 1;} void disable(){}; };
class InlineCurrentSense { public: InlineCurrentSense(float,float,int a,int b):pinA(a),pinB(b){}; int pinA=-1,pinB=-1; bool skip_align=false; void linkDriver(BLDCDriver3PWM*){}; int init(){return 1;} };
class BLDCMotor { public:
 BLDCMotor(int){};
 MotionControlType controller=MotionControlType::torque;
 TorqueControlType torque_controller=TorqueControlType::voltage;
 FOCModulationType foc_modulation=FOCModulationType::SinePWM;
 float voltage_limit=0,current_limit=0,voltage_sensor_align=0,target=0,current_sp=0,zero_electric_angle=0;
 int motion_downsample=0;
 DQ feed_forward_voltage,feed_forward_current,current,voltage;
 PID PID_current_q,PID_current_d; LPF LPF_current_q,LPF_current_d;
 Direction sensor_direction=Direction::CCW;
 void linkSensor(MagneticSensorI2C*){}; void linkDriver(BLDCDriver3PWM*){}; void linkCurrentSense(InlineCurrentSense*){}; void useMonitoring(HardwareSerial&){};
 int init(){return 1;} int initFOC(){return 1;} float shaftAngle(){return 0;} float shaftVelocity(){return 0;} void disable(){}; void enable(){}; void move(float){}; void loopFOC(){};
};
