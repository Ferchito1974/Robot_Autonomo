#pragma once
#include "robot_config.h"
#include <VL53L0X.h>

// ═══════════════════════════════════════════════════════════
//  distance_sensor.h
//  VL53L0X ToF wrapper — single unit, front-mounted.
//  I2C address 0x29 (factory default, no conflict with BNO085 0x4A
//  or Motor Shield 0x60).
// ═══════════════════════════════════════════════════════════

class DistanceSensor {
public:
    bool  begin();
    void  update();               // Call every loop — non-blocking continuous read
    float getDistanceMM();        // Last valid reading in mm (-1 if never read / timeout)
    float getDistanceCM();
    bool  isReady();

private:
    VL53L0X _tof;
    float   _lastDistanceMM;
    bool    _ready;
};

extern DistanceSensor frontTOF;
