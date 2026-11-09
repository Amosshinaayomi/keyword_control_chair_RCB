// // pose.cpp
// #include "pose.h"
// #include <Arduino.h>
// #include <task.h>
// #include <semphr.h>
// #include <math.h>

// // externs from main.ino (declare these in your main file)
// extern SemaphoreHandle_t poseMutex;
// extern pose_packet_t robotPose;

// namespace Pose {

// static bool s_inited = false;
// static int32_t s_prevTicksL = 0;
// static int32_t s_prevTicksR = 0;
// static float s_x = 0.0f;
// static float s_y = 0.0f;
// static float s_theta = 0.0f;

// static inline float normAng(float a) { return atan2f(sinf(a), cosf(a)); }

// void init(float x, float y, float theta) {
//     s_x = x; s_y = y; s_theta = normAng(theta);
//     s_prevTicksL = 0;
//     s_prevTicksR = 0;
//     s_inited = false;
// }

// void reset(float x, float y, float theta) {
//     init(x, y, theta);
// }

// void updateFromEncoders(int32_t ticksL, int32_t ticksR, float imuYawDeg, float dt, float alpha) {
//     if (!s_inited) {
//         s_prevTicksL = ticksL;
//         s_prevTicksR = ticksR;
//         s_inited = true;
//     }

//     int32_t dTicksL = ticksL - s_prevTicksL;
//     int32_t dTicksR = ticksR - s_prevTicksR;
//     s_prevTicksL = ticksL;
//     s_prevTicksR = ticksR;

//     float dL = (float)dTicksL / (float)TICKS_PER_METER;
//     float dR = (float)dTicksR / (float)TICKS_PER_METER;

//     float ds = 0.5f * (dR + dL);
//     float dtheta = (dR - dL) / (float)ROBOT_TRACK_WIDTH;
//     float theta_mid = s_theta + dtheta * 0.5f;

//     s_x += ds * cosf(theta_mid);
//     s_y += ds * sinf(theta_mid);

//     float theta_odom = normAng(s_theta + dtheta);
//     float theta_imu = imuYawDeg * DEG_TO_RAD;
//     float fused = normAng(alpha * theta_odom + (1.0f - alpha) * theta_imu);
//     s_theta = fused;

//     if (xSemaphoreTake(poseMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
//         robotPose.timestamp_ms = millis();
//         robotPose.x = s_x;
//         robotPose.y = s_y;
//         robotPose.theta = s_theta;
//         xSemaphoreGive(poseMutex);
//     }
// }

// void getInternalPose(float &out_x, float &out_y, float &out_theta) {
//     out_x = s_x; out_y = s_y; out_theta = s_theta;
// }

// } // namespace Pose
