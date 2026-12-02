#pragma once
#include "robot_config.h"

// ═══════════════════════════════════════════════════════════
//  kinematics.h
//  Cinemática inversa omni 3 ruedas
//
//  Entrada:  vx, vy (mm/s en frame del robot), omega (rad/s)
//  Salida:   RPM con signo para cada rueda
// ═══════════════════════════════════════════════════════════

struct WheelSpeeds {
    float w1;  // RPM rueda 1  (+ adelante, - atrás)
    float w2;  // RPM rueda 2
    float w3;  // RPM rueda 3
};

// Cinemática inversa: velocidad robot → RPM ruedas
WheelSpeeds inverseKinematics(float vx, float vy, float omega);

// Normaliza para que ninguna rueda supere MOTOR_MAX_RPM
void normalizeWheelSpeeds(WheelSpeeds& ws);
