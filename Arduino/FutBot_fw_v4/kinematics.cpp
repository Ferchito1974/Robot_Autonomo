#include <Arduino.h>
#include "kinematics.h"
#include <math.h>

// ═══════════════════════════════════════════════════════════
//  kinematics.cpp
// ═══════════════════════════════════════════════════════════

WheelSpeeds inverseKinematics(float vx, float vy, float omega) {
    float a1 = WHEEL1_ANGLE_DEG * M_PI / 180.0f;
    float a2 = WHEEL2_ANGLE_DEG * M_PI / 180.0f;
    float a3 = WHEEL3_ANGLE_DEG * M_PI / 180.0f;

    // Velocidad tangencial de cada rueda (mm/s)
    // v_i = -sin(θ_i)·vx + cos(θ_i)·vy + L·ω
    float v1 = -sin(a1)*vx + cos(a1)*vy + ROBOT_RADIUS_MM*omega;
    float v2 = -sin(a2)*vx + cos(a2)*vy + ROBOT_RADIUS_MM*omega;
    float v3 = -sin(a3)*vx + cos(a3)*vy + ROBOT_RADIUS_MM*omega;

    // mm/s → RPM
    WheelSpeeds ws;
    ws.w1 = (v1 / WHEEL_CIRCUMFERENCE_MM) * 60.0f;
    ws.w2 = (v2 / WHEEL_CIRCUMFERENCE_MM) * 60.0f;
    ws.w3 = (v3 / WHEEL_CIRCUMFERENCE_MM) * 60.0f;

    normalizeWheelSpeeds(ws);
    return ws;
}

void normalizeWheelSpeeds(WheelSpeeds& ws) {
    float maxAbs = max(max(abs(ws.w1), abs(ws.w2)), abs(ws.w3));
    if (maxAbs > MOTOR_MAX_RPM && maxAbs > 0.0f) {
        float scale = MOTOR_MAX_RPM / maxAbs;
        ws.w1 *= scale;
        ws.w2 *= scale;
        ws.w3 *= scale;
    }
}
