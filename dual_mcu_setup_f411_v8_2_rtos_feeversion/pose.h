// #pragma once
// // pose.h - minimal pose API (two encoders + IMU yaw)
// // Contains shared pose_packet_t so no separate file is needed.

// #include "RobotConfig.h"   // project constants: TICKS_PER_METER, ROBOT_TRACK_WIDTH, etc.
// #include <stdint.h>

// #ifndef DEG_TO_RAD
// #define DEG_TO_RAD (3.14159265358979323846f/180.0f)
// #endif
// #ifndef RAD_TO_DEG
// #define RAD_TO_DEG (180.0f/3.14159265358979323846f)
// #endif

// // ---------------------- Shared pose packet ----------------------
// typedef struct {
//     uint32_t timestamp_ms;
//     float x;
//     float y;
//     float theta;
//     float v_linear;
//     float v_angular;
//     float roll;
//     float pitch;
//     float yaw;
// } pose_packet_t;

// // ---------------------- Public Pose API ----------------------
// // Single-thread usage assumed for update; shared robotPose must be protected externally by poseMutex.
// namespace Pose {
//     void init(float x = 0.0f, float y = 0.0f, float theta = 0.0f);
//     void updateFromEncoders(int32_t ticksL, int32_t ticksR, float imuYawDeg, float dt, float alpha = 0.96f);
//     void getInternalPose(float &out_x, float &out_y, float &out_theta);
//     void reset(float x = 0.0f, float y = 0.0f, float theta = 0.0f);
// }
