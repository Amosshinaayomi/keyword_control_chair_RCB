// // pure_pursuit.cpp
// #include "pure_pursuit.h"
// #include "pose.h"
// #include <Arduino.h>
// #include <task.h>
// #include <semphr.h>
// #include <math.h>

// // externs from main.ino (declare these in your main file)
// extern SemaphoreHandle_t poseMutex;
// extern pose_packet_t robotPose;

// static const Waypoint *g_path = nullptr;
// static int g_pathLen = 0;

// void pp_setPath(const Waypoint *path, int len) {
//     g_path = path;
//     g_pathLen = len;
// }

// static inline float distf(float x1, float y1, float x2, float y2) {
//     float dx = x2 - x1, dy = y2 - y1; return sqrtf(dx*dx + dy*dy);
// }

// bool pp_update(float v_ref, float Ld, float &out_v, float &out_omega) {
//     if (!g_path || g_pathLen <= 0) { out_v = 0.0f; out_omega = 0.0f; return false; }

//     pose_packet_t p;
//     if (xSemaphoreTake(poseMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
//         p = robotPose;
//         xSemaphoreGive(poseMutex);
//     } else {
//         out_v = 0.0f; out_omega = 0.0f; return false;
//     }

//     int idx = -1;
//     for (int i = 0; i < g_pathLen; ++i) {
//         if (distf(p.x, p.y, g_path[i].x, g_path[i].y) >= Ld) { idx = i; break; }
//     }
//     if (idx == -1) idx = g_pathLen - 1;

//     float dx = g_path[idx].x - p.x;
//     float dy = g_path[idx].y - p.y;
//     float x_r =  cosf(p.theta) * dx + sinf(p.theta) * dy;
//     float y_r = -sinf(p.theta) * dx + cosf(p.theta) * dy;

//     float kappa = 0.0f;
//     if (Ld > 1e-6f) kappa = (2.0f * y_r) / (Ld * Ld);

//     out_v = v_ref;
//     out_omega = v_ref * kappa;
//     return true;
// }
