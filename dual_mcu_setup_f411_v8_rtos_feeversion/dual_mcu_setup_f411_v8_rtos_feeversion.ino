// #include "RobotConfig.h"
// #include "AHRS.h"
// #include <task.h>
// #include <EncoderManager.h>
// #include "motor_control.h"
// #include "MotionController.h"
// #include "communications.h"
// #include "comm_protocol.h"
// #include <event_groups.h>
// #include "Wire.h"
// // #include "PCF8574.h"          // disabled
// // #include <Adafruit_VL53L0X.h> // disabled

// extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
//     Serial.print("STACK OVERFLOW in ");
//     Serial.println(pcTaskName);
//     while (1);
// }

// // ==================== POSE ESTIMATOR DATA (not used, but kept for reference) ====================
// struct Pose {
//     float x;          // meters
//     float y;          // meters
//     float theta;      // radians (from IMU)
//     uint32_t timestamp_ms;
// };
// Pose currentPose;
// SemaphoreHandle_t poseMutex;

// // ==================== PLANNER COMMAND ====================
// struct PlannerCommand {
//     float linear;        // m/s
//     float angular;       // rad/s – always 0
//     float heading_deg;   // degrees (desired heading)
//     bool valid;
//     uint32_t timestamp_ms;
// };
// PlannerCommand plannerCmd;
// SemaphoreHandle_t plannerMutex;

// // ==================== FINAL COMMAND (not used) ====================
// struct FinalCommand {
//     float linear;
//     float angular;
//     uint8_t mode;
//     uint32_t timestamp_ms;
// };
// FinalCommand finalCmd;
// SemaphoreHandle_t finalMutex;

// // ==================== SPEED TEST LOG STRUCT ====================
// typedef struct __attribute__((packed)) {
//     uint32_t timestamp_ms;
//     float leftVoltage;
//     float rightVoltage;
//     float leftSpeed;
//     float rightSpeed;
//     float yawRate;
//     uint8_t isForward;
// } speed_test_log_t;

// #define MAX_SPEED_TEST_LOGS  64
// speed_test_log_t logBuffer[MAX_SPEED_TEST_LOGS];
// uint8_t logBufferCount = 0;

// // ==================== EVENT GROUP & SYSTEM FLAGS ====================
// #define EVT_RUNNING         (1 << 0)
// #define EVT_CALIB_REQUEST   (1 << 1)
// #define EVT_CALIBRATED      (1 << 2)
// EventGroupHandle_t sysEventGroup;

// bool isSystemReady() {
//     EventBits_t bits = xEventGroupGetBits(sysEventGroup);
//     return (bits & EVT_RUNNING) && (bits & EVT_CALIBRATED) && !(bits & EVT_CALIB_REQUEST);
// }

// // ==================== GLOBAL OBJECTS ====================
// EncoderManager encoderManager;
// AHRS ahrs(SDA_PIN, SCL_PIN, 4000000UL);
// MotionController motionController;

// motionSensorPacket_t ahrsData;
// SemaphoreHandle_t ahrsMutex;
// pwrStatus_t lastestPwrStatus;
// SemaphoreHandle_t sysPwrMutex;
// bool hardwareInitialized = false;
// uint8_t hardwareSensorStatus = 0;

// SemaphoreHandle_t speedTestSemaphore;
// volatile bool speedTestMode = false;
// volatile bool speedTestRunning = false;
// volatile float speedTestLeftVoltage = 0;
// volatile float speedTestRightVoltage = 0;
// volatile bool speedTestDone = false;

// TaskHandle_t ahrsHandle = NULL;
// TaskHandle_t motionSensorHandle = NULL;
// TaskHandle_t printHandle = NULL;
// TaskHandle_t powerHandle = NULL;
// TaskHandle_t motorHandle = NULL;
// TaskHandle_t motionControllerHandle = NULL;

// // ==================== FUNCTION DECLARATIONS ====================
// bool initAllHardware(uint8_t* errorCode);
// void calibrateMagnetometer2D(int duration);
// void appendSpeedTestLog(const speed_test_log_t &log);
// void dumpSpeedTestLogs();
// void resetSpeedTestLogs();
// void printBufferLogs();

// // Task prototypes
// void ahrsTask(void *pvParameters);
// void powerTask(void *pvParameters);
// void ahrsCalibrationTask(void *pvParameters);
// void motionSensorTask(void *pvParameters);
// void serialTask(void *pvParameters);
// void printTask(void *pvParameters);
// void motorTask(void *pvParameters);
// void speedTestTask(void *pvParameters);
// void motionControllerTask(void *pvParameters);
// void poseEstimatorTask(void *pvParameters);   // kept but disabled
// void pathPlannerTask(void *pvParameters);     // kept but disabled
// void simpleBoxPathTask(void *pvParameters);   // NEW

// // ==================== TASKS ====================

// // ---------- NEW: Simplified Test – Straight Line with 180° Turn, Two Methods ----------
// void testPathTask(void *pvParameters) {
//     // Wait for system ready
//     while (!isSystemReady()) {
//         vTaskDelay(pdMS_TO_TICKS(100));
//     }
//     // Wait additional 3 seconds to settle
//     vTaskDelay(pdMS_TO_TICKS(3000));
//     Serial.println("TestPath: Starting test (two turning methods).");

//     const float SPEED = 0.25f;          // m/s
//     const float STRAIGHT_DURATION_MS = 3000; // 3 seconds forward/back
//     const float TURN_SPEED_RADPS = 0.6; // rad/s for method 2
//     const float TURN_TOLERANCE_DEG = 2.0; // degrees tolerance for method 2

//     // Get initial heading (degrees)
//     float startHeading = 0;
//     {
//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);
//         startHeading = localData.yaw;
//     }

//     // ---- Method 1: Heading lock + setStraight(0) for turn (fixed delay) ----
//     Serial.println("Method 1: Heading lock turn (delay-based)");
//     float currentHeading = startHeading;

//     // 1a. Move forward
//     motionController.setHeadingSetpoint(currentHeading, true);
//     motionController.setStraight(SPEED);
//     vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));
//     motionController.setTargetVelocity(0, 0);
//     vTaskDelay(pdMS_TO_TICKS(500));

//     // 1b. Turn 180° using heading lock (setStraight(0))
//     currentHeading += 180.0f;
//     if (currentHeading >= 360.0f) currentHeading -= 360.0f;
//     motionController.setHeadingSetpoint(currentHeading, true);
//     motionController.setStraight(0);  // turn in place with heading PID
//     // Wait a fixed time (estimate based on turn speed) – we'll use 3 seconds (adjust if needed)
//     vTaskDelay(pdMS_TO_TICKS(3000));
//     motionController.setTargetVelocity(0, 0);
//     vTaskDelay(pdMS_TO_TICKS(500));

//     // 1c. Move back (opposite direction)
//     motionController.setHeadingSetpoint(currentHeading, true);
//     motionController.setStraight(SPEED);
//     vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));
//     motionController.setTargetVelocity(0, 0);
//     vTaskDelay(pdMS_TO_TICKS(1000));
//     Serial.println("Method 1 complete.");

//     // ---- Method 2: Velocity mode for turn (yaw feedback) ----
//     Serial.println("Method 2: Velocity mode turn (yaw feedback)");

//     // Reset heading reference: we'll capture current yaw as new start
//     float startYaw2 = 0;
//     {
//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);
//         startYaw2 = localData.yaw;
//     }

//     // 2a. Move forward
//     motionController.setHeadingSetpoint(startYaw2, true);
//     motionController.setStraight(SPEED);
//     vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));
//     motionController.setTargetVelocity(0, 0);
//     vTaskDelay(pdMS_TO_TICKS(500));

//     // 2b. Turn 180° using velocity mode (setTargetVelocity)
//     float targetYaw = startYaw2 + 180.0f;
//     if (targetYaw >= 360.0f) targetYaw -= 360.0f;
//     // Determine turn direction: left turn (positive) or right (negative)
//     // Compute shortest angular difference
//     float diff = targetYaw - startYaw2;
//     while (diff > 180.0f) diff -= 360.0f;
//     while (diff < -180.0f) diff += 360.0f;
//     float omega = (diff > 0) ? TURN_SPEED_RADPS : -TURN_SPEED_RADPS;
//     motionController.setTargetVelocity(0, omega);
//     // Monitor yaw until we reach target
//     bool turnDone = false;
//     while (!turnDone) {
//         float currentYaw;
//         {
//             motionSensorPacket_t localData;
//             xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//             localData = ahrsData;
//             xSemaphoreGive(ahrsMutex);
//             currentYaw = localData.yaw;
//         }
//         float error = targetYaw - currentYaw;
//         while (error > 180.0f) error -= 360.0f;
//         while (error < -180.0f) error += 360.0f;
//         if (fabs(error) <= TURN_TOLERANCE_DEG) {
//             turnDone = true;
//         }
//         vTaskDelay(pdMS_TO_TICKS(50)); // check every 50ms
//     }
//     motionController.setTargetVelocity(0, 0);
//     vTaskDelay(pdMS_TO_TICKS(500));
//     Serial.printf("Turn done, final yaw: %.2f deg\n", targetYaw);

//     // 2c. Move back
//     motionController.setHeadingSetpoint(targetYaw, true);
//     motionController.setStraight(SPEED);
//     vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));
//     motionController.setTargetVelocity(0, 0);
//     vTaskDelay(pdMS_TO_TICKS(1000));
//     Serial.println("Method 2 complete.");

//     // ---- Test finished ----
//     motionController.setTargetVelocity(0, 0);
//     Serial.println("TestPath: All tests done.");
//     vTaskSuspend(NULL);
// }


// // ---------- NEW: Simple Timed Square Path (no pose feedback) ----------
// void simpleBoxPathTask(void *pvParameters) {
//     // Wait for system ready
//     while (!isSystemReady()) {
//         vTaskDelay(pdMS_TO_TICKS(100));
//     }

//     // Wait additional 3 seconds to settle after calibration
//     vTaskDelay(pdMS_TO_TICKS(3000));
//     Serial.println("SimpleBoxPath: Starting square path (timed).");

//     const float SPEED = 0.25f;               // m/s
//     const float STRAIGHT_DURATION_MS = 3000; // time to move straight (adjust to your desired distance)
//     const float TURN_DURATION_MS = 1500;     // time to turn 90° (tune based on your robot)

//     // Get current heading (degrees)
//     float currentHeading = 0;
//     {
//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);
//         currentHeading = localData.yaw; // degrees
//     }

//     int sides = 0;
//     while (sides < 4) {
//         // ---- 1. Move straight ----
//         // Lock heading and set forward speed
//         motionController.setHeadingSetpoint(currentHeading, true);
//         motionController.setStraight(SPEED);
//         vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));

//         // ---- 2. Stop firmly ----
//         motionController.setTargetVelocity(0, 0);
//         vTaskDelay(pdMS_TO_TICKS(200)); // short pause to settle

//         // ---- 3. Turn 90° left ----
//         currentHeading += 90.0f;
//         if (currentHeading >= 360.0f) currentHeading -= 360.0f;
//         // Set new heading and keep speed zero (turning in place with heading lock)
//         // This uses setStraight(0) while heading setpoint is updated – the heading PID will rotate the robot.
//         motionController.setHeadingSetpoint(currentHeading, true);
//         motionController.setStraight(0);
//         vTaskDelay(pdMS_TO_TICKS(TURN_DURATION_MS));

//         // ---- 4. Stop again ----
//         motionController.setTargetVelocity(0, 0);
//         vTaskDelay(pdMS_TO_TICKS(200));

//         sides++;
//         Serial.printf("SimpleBoxPath: side %d done, heading %.2f deg\n", sides, currentHeading);
//     }

//     // ---- Square complete ----
//     motionController.setTargetVelocity(0, 0);
//     Serial.println("SimpleBoxPath: Square complete.");
//     vTaskSuspend(NULL); // suspend this task forever
// }

// // ---------- Pose Estimator (disabled – kept for reference) ----------
// void poseEstimatorTask(void *pvParameters) {
//     // Disabled – not used in this simplified version
//     for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
// }

// // ---------- Path Planner (disabled – kept for reference) ----------
// void pathPlannerTask(void *pvParameters) {
//     // Disabled – not used in this simplified version
//     for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
// }

// // ---------- Motion Controller Task (20 Hz) ----------
// void motionControllerTask(void *pvParameters) {
//     const uint8_t task_period = 50;
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(task_period);
//     CONTROL_DT = task_period / 1000.0f;
//     static uint32_t prevTimestamp_ms = 0;
//     float dt = CONTROL_DT;

//     static float last_yawRate = 0.0f;
//     const float HYST_IN = (DEG_TO_RAD * 0.5f);
//     const float HYST_OUT = (DEG_TO_RAD * 1.0f);
//     static uint32_t lastPrintMs = 0;

//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }

//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);

//         if (prevTimestamp_ms == 0) {
//             dt = CONTROL_DT;
//         } else {
//             uint32_t now_ms = localData.timestamp_ms;
//             uint32_t delta_ms = (now_ms >= prevTimestamp_ms) ? (now_ms - prevTimestamp_ms)
//                                                              : (UINT32_MAX - prevTimestamp_ms + now_ms + 1);
//             dt = (float)delta_ms / 1000.0f;
//             if (dt <= 0.0f || dt > 0.5f) dt = CONTROL_DT;
//         }
//         prevTimestamp_ms = localData.timestamp_ms;

//         float leftTicksAvg  = (float)localData.encoder_ticks[0];
//         float rightTicksAvg = (float)localData.encoder_ticks[3];
//         float yawRad = localData.yaw * DEG_TO_RAD;
//         float yawRateFiltered_rad = localData.yawRateFiltered * DEG_TO_RAD;

//         if (fabsf(yawRateFiltered_rad) < HYST_IN) {
//             yawRateFiltered_rad = 0.0f;
//         } else if (fabsf(yawRateFiltered_rad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) {
//             yawRateFiltered_rad = 0.0f;
//         }
//         last_yawRate = yawRateFiltered_rad;

//         // ---- We no longer use plannerCmd; motion controller is driven by direct API calls from simpleBoxPathTask ----
//         // But we still need to call update() with the current target velocities.
//         // The motionController holds internal targets set by setStraight/setTargetVelocity.
//         // So we just call update() without reading plannerCmd.

//         float motorsVolt[2] = {0.0f, 0.0f};
//         motionController.update(leftTicksAvg, rightTicksAvg, yawRad, yawRateFiltered_rad, dt, motorsVolt);

//         setLeftMotorsVoltage(motorsVolt[0]);
//         setRightMotorsVoltage(motorsVolt[1]);

//         bool leftMotorDir  = (motorsVolt[0] >= 0.0f);
//         bool rightMotorDir = (motorsVolt[1] >= 0.0f);
//         encoderManager.setDirection(0, leftMotorDir);
//         encoderManager.setDirection(2, leftMotorDir);
//         encoderManager.setDirection(1, rightMotorDir);
//         encoderManager.setDirection(3, rightMotorDir);

//         uint32_t now = millis();
//         if (now - lastPrintMs >= 1000) {
//             lastPrintMs = now;
//             Serial.printf("MCtrl: dt=%.3f L=%.1f R=%.1f yaw=%.2f yawRate=%.2f V_L=%.2f V_R=%.2f\n",
//                           dt, leftTicksAvg, rightTicksAvg, localData.yaw, localData.yawRateFiltered,
//                           motorsVolt[0], motorsVolt[1]);
//             Serial.flush();
//         }

//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ---------- Existing Tasks (unchanged) ----------
// void motionSensorTask(void *pvParameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(5);
//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         motionSensorPacket_t localData;
//         localData.timestamp_ms = millis();
//         localData.roll = ahrs.getRoll();
//         localData.pitch = ahrs.getPitch();
//         localData.yaw = ahrs.getYaw();
//         localData.yawRate = ahrs.getYawRate();

//         static float filteredYawRate = 0.0f;
//         static bool first = true;
//         const float alpha = 0.15f;
//         if (first) { filteredYawRate = localData.yawRate; first = false; }
//         else filteredYawRate = alpha * localData.yawRate + (1.0f - alpha) * filteredYawRate;
//         localData.yawRateFiltered = filteredYawRate;

//         localData.encoder_ticks[0] = encoderManager.getTicks(0);
//         localData.encoder_ticks[3] = encoderManager.getTicks(3);

//         ahrs.getAccel(localData.accel_g);
//         ahrs.getGyro(localData.gyro_dps);

//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         ahrsData = localData;
//         xSemaphoreGive(ahrsMutex);

//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// void powerTask(void *parameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(20);
//     for(;;) {
//         uint32_t adcSum = 0;
//         for(uint8_t i = 0; i < 5; i++) adcSum += analogRead(BATTERY_PIN);
//         float avgAdc = (float)adcSum / 5;
//         BATTERY_VOLTAGE = (avgAdc / 930) * BATTERY_FULL_VOLT;
//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// void ahrsTask(void *pvParameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(5);
//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         ahrs.update();
//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// void ahrsCalibrationTask(void *pvParameters) {
//     xEventGroupWaitBits(sysEventGroup, EVT_RUNNING, pdFALSE, pdFALSE, portMAX_DELAY);
//     Serial.println("Calibration task started.");
//     xEventGroupSetBits(sysEventGroup, EVT_CALIB_REQUEST);
//     xEventGroupClearBits(sysEventGroup, EVT_CALIBRATED);

//     while (BATTERY_VOLTAGE < 9.0f) vTaskDelay(pdMS_TO_TICKS(10));
//     Serial.println("Battery OK. Starting IMU calibration...");
//     ahrs.calibrateIMU();

//     Serial.println("IMU calibration done. Starting 2D mag calibration...");
//     calibrateMagnetometer2D(13000);
//     Serial.println("Magnetometer calibration done.");

//     Serial.println("Waiting for AHRS to settle...");
//     const float THRESHOLD = 0.1f;
//     const int REQUIRED = 30;
//     int stableCount = 0;
//     float lastYaw = ahrs.getYaw();
//     while (stableCount < REQUIRED) {
//         ahrs.update();
//         float currentYaw = ahrs.getYaw();
//         if (fabs(currentYaw - lastYaw) < THRESHOLD) stableCount++;
//         else stableCount = 0;
//         lastYaw = currentYaw;
//         vTaskDelay(pdMS_TO_TICKS(2));
//     }

//     xEventGroupClearBits(sysEventGroup, EVT_CALIB_REQUEST);
//     xEventGroupSetBits(sysEventGroup, EVT_CALIBRATED);
//     Serial.println("Calibration complete.");

//     vTaskDelay(pdMS_TO_TICKS(1000));
//     if (!speedTestRunning) {
//         speedTestMode = true;
//         xSemaphoreGive(speedTestSemaphore);
//         Serial.println("Auto‑starting speed test.");
//     }
//     vTaskSuspend(NULL);
// }

// void motorTask(void *pvParameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(50);
//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         if (BATTERY_VOLTAGE >= 9.0) {
//             if (speedTestMode) {
//                 bool leftMotorDir  = (speedTestLeftVoltage  >= 0);
//                 bool rightMotorDir = (speedTestRightVoltage >= 0);
//                 setLeftMotorsVoltage(speedTestLeftVoltage);
//                 setRightMotorsVoltage(speedTestRightVoltage);
//                 encoderManager.setDirection(0, leftMotorDir);
//                 encoderManager.setDirection(3, rightMotorDir);
//             } else {
//                 setLeftMotorsVoltage(0);
//                 setRightMotorsVoltage(0);
//             }
//         }
//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ==================== SPEED TEST TASK ====================
// void speedTestTask(void *pvParameters) {
//     const float voltageSteps[] = {2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 11.5};
//     const int runTimeMs = 1000;
//     const int settleTimeMs = 2000;
//     const int numSteps = sizeof(voltageSteps) / sizeof(voltageSteps[0]);

//     for (;;) {
//         if (!isSystemReady()) {
//             vTaskDelay(pdMS_TO_TICKS(10));
//             continue;
//         }
//         xSemaphoreTake(speedTestSemaphore, portMAX_DELAY);

//         if (speedTestMode) {
//             speedTestRunning = true;
//             speedTestDone = false;
//             Serial.println("TEST_START");
//             resetSpeedTestLogs();

//             speed_test_log_t log;

//             for (uint8_t i = 0; i < numSteps; i++) {
//                 float voltage = voltageSteps[i];

//                 // ---- Forward ----
//                 speedTestLeftVoltage = voltage;
//                 speedTestRightVoltage = voltage;
//                 Serial.printf("FORWARD,%.2f\n", voltage);

//                 int32_t initLeft = encoderManager.getTicks(0);
//                 int32_t initRight = encoderManager.getTicks(3);
//                 float yaw_start;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_start = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 TickType_t xLastWakeTime = xTaskGetTickCount();
//                 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

//                 int32_t finalLeft = encoderManager.getTicks(0);
//                 int32_t finalRight = encoderManager.getTicks(3);
//                 float yaw_end;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_end = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 speedTestLeftVoltage = 0;
//                 speedTestRightVoltage = 0;

//                 float dt = runTimeMs / 1000.0f;
//                 float leftSpeed = (finalLeft - initLeft) / dt;
//                 float rightSpeed = (finalRight - initRight) / dt;
//                 float yawRate_dps = (yaw_end - yaw_start) / dt;

//                 log.timestamp_ms = millis();
//                 log.leftVoltage = voltage;
//                 log.rightVoltage = voltage;
//                 log.leftSpeed = leftSpeed;
//                 log.rightSpeed = rightSpeed;
//                 log.yawRate = yawRate_dps;
//                 log.isForward = 1;
//                 Serial.printf("FWD_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//                               log.leftVoltage, log.rightVoltage,
//                               log.leftSpeed, log.rightSpeed, log.yawRate);
//                 appendSpeedTestLog(log);
//                 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(settleTimeMs));

//                 // ---- Backward ----
//                 speedTestLeftVoltage = -voltage;
//                 speedTestRightVoltage = -voltage;
//                 Serial.printf("BACKWARD,%.2f\n", voltage);

//                 int32_t initLeftB = encoderManager.getTicks(0);
//                 int32_t initRightB = encoderManager.getTicks(3);
//                 float yaw_startB;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_startB = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 xLastWakeTime = xTaskGetTickCount();
//                 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

//                 int32_t finalLeftB = encoderManager.getTicks(0);
//                 int32_t finalRightB = encoderManager.getTicks(3);
//                 float yaw_endB;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_endB = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 speedTestLeftVoltage = 0;
//                 speedTestRightVoltage = 0;

//                 float leftSpeedB = (finalLeftB - initLeftB) / dt;
//                 float rightSpeedB = (finalRightB - initRightB) / dt;
//                 float yawRateB = (yaw_endB - yaw_startB) / dt;

//                 log.timestamp_ms = millis();
//                 log.leftVoltage = -voltage;
//                 log.rightVoltage = -voltage;
//                 log.leftSpeed = leftSpeedB;
//                 log.rightSpeed = rightSpeedB;
//                 log.yawRate = yawRateB;
//                 log.isForward = 0;
//                 Serial.printf("BACK_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//                               log.leftVoltage, log.rightVoltage,
//                               log.leftSpeed, log.rightSpeed, log.yawRate);
//                 appendSpeedTestLog(log);
//                 vTaskDelay(pdMS_TO_TICKS(settleTimeMs));
//             }

//             // Turn tests
//             for (uint8_t i = 0; i < numSteps; i++) {
//                 float voltage = voltageSteps[i];

//                 // Left turn
//                 speedTestLeftVoltage = -voltage;
//                 speedTestRightVoltage = voltage;
//                 Serial.printf("TURN_LEFT,%.2f\n", voltage);

//                 int32_t initLeft = encoderManager.getTicks(0);
//                 int32_t initRight = encoderManager.getTicks(3);
//                 float yaw_start;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_start = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 TickType_t xLastWakeTime = xTaskGetTickCount();
//                 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

//                 int32_t finalLeft = encoderManager.getTicks(0);
//                 int32_t finalRight = encoderManager.getTicks(3);
//                 float yaw_end;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_end = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 speedTestLeftVoltage = 0;
//                 speedTestRightVoltage = 0;

//                 float dt = runTimeMs / 1000.0f;
//                 float leftSpeed = (finalLeft - initLeft) / dt;
//                 float rightSpeed = (finalRight - initRight) / dt;
//                 float yawRate_dps = (yaw_end - yaw_start) / dt;

//                 log.timestamp_ms = millis();
//                 log.leftVoltage = -voltage;
//                 log.rightVoltage = voltage;
//                 log.leftSpeed = leftSpeed;
//                 log.rightSpeed = rightSpeed;
//                 log.yawRate = yawRate_dps;
//                 log.isForward = 2;
//                 Serial.printf("TURN_LEFT_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//                               log.leftVoltage, log.rightVoltage,
//                               log.leftSpeed, log.rightSpeed, log.yawRate);
//                 appendSpeedTestLog(log);
//                 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(settleTimeMs));

//                 // Right turn
//                 speedTestLeftVoltage = voltage;
//                 speedTestRightVoltage = -voltage;
//                 Serial.printf("TURN_RIGHT,%.2f\n", voltage);

//                 int32_t initLeftR = encoderManager.getTicks(0);
//                 int32_t initRightR = encoderManager.getTicks(3);
//                 float yaw_startR;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_startR = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 xLastWakeTime = xTaskGetTickCount();
//                 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

//                 int32_t finalLeftR = encoderManager.getTicks(0);
//                 int32_t finalRightR = encoderManager.getTicks(3);
//                 float yaw_endR;
//                 xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//                 yaw_endR = ahrsData.yaw;
//                 xSemaphoreGive(ahrsMutex);

//                 speedTestLeftVoltage = 0;
//                 speedTestRightVoltage = 0;

//                 float leftSpeedR = (finalLeftR - initLeftR) / dt;
//                 float rightSpeedR = (finalRightR - initRightR) / dt;
//                 float yawRateR = (yaw_endR - yaw_startR) / dt;

//                 log.timestamp_ms = millis();
//                 log.leftVoltage = voltage;
//                 log.rightVoltage = -voltage;
//                 log.leftSpeed = leftSpeedR;
//                 log.rightSpeed = rightSpeedR;
//                 log.yawRate = yawRateR;
//                 log.isForward = 3;
//                 Serial.printf("TURN_RIGHT_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//                               log.leftVoltage, log.rightVoltage,
//                               log.leftSpeed, log.rightSpeed, log.yawRate);
//                 appendSpeedTestLog(log);
//                 vTaskDelay(pdMS_TO_TICKS(settleTimeMs));
//             }

//             speedTestDone = true;
//             printBufferLogs();
//             speedTestMode = false;
//             speedTestRunning = false;
//             speedTestLeftVoltage = 0;
//             speedTestRightVoltage = 0;
//             Serial.println("TEST_END");
//         }
//     }
// }

// // ==================== PRINT TASK ====================
// void printTask(void *pvParameters) {
//     for (;;) {
//         if (!isSystemReady()) {
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);
//         printAHRSPacket(localData);
//         vTaskDelay(1000 / portTICK_PERIOD_MS);
//     }
// }

// // ==================== SERIAL COMMAND TASK ====================
// void serialTask(void *pvParameters) {
//     Serial.println("Serial task started.");
//     for (;;) {
//         if (speedTestDone) {
//             Serial.println("test is done - printing logs...");
//             printBufferLogs();
//             Serial.flush();
//             speedTestDone = false;
//         }

//         if (Serial.available()) {
//             String cmd = Serial.readStringUntil('\n');
//             cmd.trim();
//             if (cmd == "dumplog" || cmd == "printlog") {
//                 dumpSpeedTestLogs();
//             }
//             else if (cmd == "resetlog") {
//                 resetSpeedTestLogs();
//             }
//             else if (cmd == "speedtest" && !speedTestRunning) {
//                 speedTestMode = true;
//                 xSemaphoreGive(speedTestSemaphore);
//             }
//             else if (cmd == "showbuffer") {
//                 printBufferLogs();
//             }
//         }
//         vTaskDelay(pdMS_TO_TICKS(200));
//     }
// }

// // ==================== LOG BUFFER FUNCTIONS ====================
// void resetSpeedTestLogs() {
//     logBufferCount = 0;
//     Serial.println("Speed test logs reset (buffer cleared).");
// }

// void appendSpeedTestLog(const speed_test_log_t &log) {
//     if (logBufferCount < MAX_SPEED_TEST_LOGS) {
//         logBuffer[logBufferCount++] = log;
//     } else {
//         Serial.println("Log buffer overflow! Some logs lost.");
//     }
// }

// void printBufferLogs() {
//     Serial.println("==== RAM Buffer Logs ====");
//     Serial.flush();
//     if (logBufferCount == 0) {
//         Serial.println("No logs in buffer.");
//         Serial.println("===========================");
//         Serial.flush();
//         return;
//     }
//     const char* typeStr[] = {"BACK", "FWD", "L_TURN", "R_TURN"};
//     for (uint8_t i = 0; i < logBufferCount; i++) {
//         speed_test_log_t &log = logBuffer[i];
//         uint8_t type = log.isForward & 0x03;
//         Serial.printf("Log %d: %s time=%lu, L_V=%.2f, R_V=%.2f, L_Speed=%.2f, R_Speed=%.2f, YawRate=%.2f\n",
//                       i, typeStr[type],
//                       log.timestamp_ms, log.leftVoltage, log.rightVoltage,
//                       log.leftSpeed, log.rightSpeed, log.yawRate);
//         Serial.flush();
//     }
//     Serial.println("===========================");
//     Serial.flush();
// }

// void dumpSpeedTestLogs() {
//     Serial.println("==== Stored Speed Test Logs ====");
//     if (logBufferCount == 0) {
//         Serial.println("No logs found in RAM buffer.");
//         Serial.println("================================");
//         return;
//     }
//     const char* typeStr[] = {"BACK", "FWD", "L_TURN", "R_TURN"};
//     for (uint8_t i = 0; i < logBufferCount; i++) {
//         speed_test_log_t &log = logBuffer[i];
//         uint8_t type = log.isForward & 0x03;
//         Serial.printf("Log %d: %s time=%lu, L_V=%.2f, R_V=%.2f, L_Speed=%.2f, R_Speed=%.2f, YawRate=%.2f\n",
//                       i, typeStr[type],
//                       log.timestamp_ms, log.leftVoltage, log.rightVoltage,
//                       log.leftSpeed, log.rightSpeed, log.yawRate);
//     }
//     Serial.println("================================");
//     Serial.flush();
// }

// // ==================== SETUP ====================
// void setup() {
//     Serial.begin(115200);
//     delay(2000);

//     // Create mutexes
//     ahrsMutex = xSemaphoreCreateMutex();
//     sysPwrMutex = xSemaphoreCreateMutex();
//     speedTestSemaphore = xSemaphoreCreateBinary();
//     sysEventGroup = xEventGroupCreate();
//     poseMutex = xSemaphoreCreateMutex();
//     plannerMutex = xSemaphoreCreateMutex();
//     finalMutex = xSemaphoreCreateMutex(); // still needed but unused

//     if (!ahrsMutex || !sysPwrMutex || !speedTestSemaphore || !sysEventGroup ||
//         !poseMutex || !plannerMutex || !finalMutex) {
//         Serial.println("Mutex/EventGroup creation failed!");
//         while (1);
//     }

//     if (initAllHardware(&hardwareSensorStatus)) {
//         hardwareInitialized = true;
//         xEventGroupSetBits(sysEventGroup, EVT_RUNNING);
//     } else {
//         while (1);
//     }

//     // Create tasks
//     xTaskCreate(ahrsTask, "AHRS", 1024, NULL, 5, &ahrsHandle);
//     xTaskCreate(motionSensorTask, "MotionSensor", 1024, NULL, 4, &motionSensorHandle);
//     xTaskCreate(powerTask, "Power", 1024, NULL, 1, &powerHandle);
//     xTaskCreate(motionControllerTask, "MotionCtrl", 2048, NULL, 3, NULL);
//     xTaskCreate(ahrsCalibrationTask, "Calibration", 2048, NULL, 5, NULL);
//     xTaskCreate(serialTask, "Serial", 1024, NULL, 6, NULL);
//     // xTaskCreate(motorTask, "Motor", 1024, NULL, 3, &motorHandle);
//     // xTaskCreate(speedTestTask, "SpeedTest", 4096, NULL, 2, NULL);
//     xTaskCreate(printTask, "Print", 2048, NULL, 0, &printHandle);

//     // NEW: start the simple timed square path task (instead of the old planner/pose)
//     // xTaskCreate(simpleBoxPathTask, "BoxPath", 2048, NULL, 2, NULL);

//     // Disabled tasks (kept for reference)
//     // xTaskCreate(poseEstimatorTask, "PoseEst", 1024, NULL, 3, NULL);
//     // xTaskCreate(pathPlannerTask, "Planner", 2048, NULL, 2, NULL);
//     // xTaskCreate(tofSensorTask, "TOF", 4096, NULL, 2, NULL);
//     // xTaskCreate(obstacleWatchdogTask, "Watchdog", 2048, NULL, 4, NULL);
// // In setup(), replace the task creation line:
// // xTaskCreate(simpleBoxPathTask, "BoxPath", 2048, NULL, 2, NULL);
// xTaskCreate(testPathTask, "TestPath", 2048, NULL, 2, NULL);
//     Serial.println("All tasks created. Speed test will auto‑start after calibration.");
//     vTaskStartScheduler();
// }

// void loop() {
//     // Not used
// }

// // ==================== HARDWARE INIT ====================
// bool initAllHardware(uint8_t* errorCode) {
//     pinMode(LED_BUILTIN, OUTPUT);
//     if(!ahrs.begin()) {
//         Serial.println("AHRS initialization failed! Halt.");
//         *errorCode = 1;
//         return false;
//     }
//     Serial.println("IMU and Fusion Library Initialized.");

//     bool initMotors = initMotorDrivers();
//     if(!initMotors) {
//         Serial.println("Motor driver initialization failed");
//         *errorCode = 2;
//         return false;
//     }
//     STMPWMTimer::debug();
//     encoderManager.setDebounceBits(6);
//     if(!encoderManager.addEncoder(ENCODER_PIN_1)) {
//         *errorCode = 3;
//         Serial.println("encoder 1 initialization failed");
//         return false;
//     }
//     if(!encoderManager.addEncoder(ENCODER_PIN_2)) {
//         *errorCode = 3;
//         Serial.println("encoder 2 initialization failed");
//         return false;
//     }
//     if(!encoderManager.addEncoder(ENCODER_PIN_3)) {
//         *errorCode = 3;
//         Serial.println("encoder 3 initialization failed");
//         return false;
//     }
//     if(!encoderManager.addEncoder(ENCODER_PIN_4)) {
//         *errorCode = 3;
//         Serial.println("encoder 4 initialization failed");
//         return false;
//     }
//     encoderManager.setDebounceBits(6);
//     if(!encoderManager.begin(5000, TIM2)) {
//         Serial.println("Encoder manager failed");
//         *errorCode = 3;
//         return false;
//     }
//     encoderManager.printDebugInfo();
//     return true;
// }

// // ==================== FIXED MAG CALIBRATION ====================
// void calibrateMagnetometer2D(int duration) {
//     Serial.println("2D Mag Cal: Spin robot 360° slowly in place...");
//     ahrs.mag.startCalibration();

//     const int stepDelayMs = 200;
//     const int halfDuration = duration / 2;
//     int steps = halfDuration / stepDelayMs;
//     if (steps < 1) steps = 1;

//     float voltage = 6.3;

//     // ---- First half: clockwise ----
//     Serial.println("Cal: Spinning clockwise...");
//     for (int i = 0; i < steps; i++) {
//         ahrs.mag.updateCalibration();
//         int leftVoltage = -voltage;
//         int rightVoltage = voltage;
//         bool leftMotorDir = (leftVoltage >= 0);
//         bool rightMotorDir = (rightVoltage >= 0);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         encoderManager.setDirection(0, leftMotorDir);
//         encoderManager.setDirection(1, leftMotorDir);
//         encoderManager.setDirection(2, rightMotorDir);
//         encoderManager.setDirection(3, rightMotorDir);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
//     }
//     setLeftMotorsVoltage(0);
//     setRightMotorsVoltage(0);
//     vTaskDelay(pdMS_TO_TICKS(500));

//     // ---- Second half: counter‑clockwise ----
//     Serial.println("Cal: Spinning counter‑clockwise...");
//     for (int i = 0; i < steps; i++) {
//         ahrs.mag.updateCalibration();
//         int leftVoltage = voltage;
//         int rightVoltage = -voltage;
//         bool leftMotorDir = (leftVoltage >= 0);
//         bool rightMotorDir = (rightVoltage >= 0);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         encoderManager.setDirection(0, leftMotorDir);
//         encoderManager.setDirection(1, leftMotorDir);
//         encoderManager.setDirection(2, rightMotorDir);
//         encoderManager.setDirection(3, rightMotorDir);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
//     }
//     setLeftMotorsVoltage(0);
//     setRightMotorsVoltage(0);
//     vTaskDelay(pdMS_TO_TICKS(500));

//     ahrs.mag.endCalibration();
//     encoderManager.printAllTicks();
//     encoderManager.resetAllTicks();
//     encoderManager.setDirection(0, 1);
//     encoderManager.setDirection(1, 1);
//     encoderManager.setDirection(2, 1);
//     encoderManager.setDirection(3, 1);
//     Serial.println("Mag Calibration done.");
//     encoderManager.printDebugInfo();
// }

 
// #include "RobotConfig.h"
// #include "AHRS.h"
// #include <task.h>
// #include <EncoderManager.h>
// #include "motor_control.h"
// #include "MotionController.h"
// #include "communications.h"
// #include "comm_protocol.h"
// #include <event_groups.h>
// #include "Wire.h"

// extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
//     Serial.print("STACK OVERFLOW in ");
//     Serial.println(pcTaskName);
//     while (1);
// }

// // ==================== POSE ESTIMATOR DATA (not used, kept) ====================
// struct Pose {
//     float x;
//     float y;
//     float theta;
//     uint32_t timestamp_ms;
// };
// Pose currentPose;
// SemaphoreHandle_t poseMutex;

// // ==================== PLANNER COMMAND ====================
// struct PlannerCommand {
//     float linear;
//     float angular;
//     float heading_deg;
//     bool valid;
//     uint32_t timestamp_ms;
// };
// PlannerCommand plannerCmd;
// SemaphoreHandle_t plannerMutex;

// // ==================== FINAL COMMAND (not used) ====================
// struct FinalCommand {
//     float linear;
//     float angular;
//     uint8_t mode;
//     uint32_t timestamp_ms;
// };
// FinalCommand finalCmd;
// SemaphoreHandle_t finalMutex;

// // ==================== SPEED TEST LOG STRUCT ====================
// typedef struct __attribute__((packed)) {
//     uint32_t timestamp_ms;
//     float leftVoltage;
//     float rightVoltage;
//     float leftSpeed;
//     float rightSpeed;
//     float yawRate;
//     uint8_t isForward;
// } speed_test_log_t;

// #define MAX_SPEED_TEST_LOGS  64
// speed_test_log_t logBuffer[MAX_SPEED_TEST_LOGS];
// uint8_t logBufferCount = 0;

// // ==================== EVENT GROUP & SYSTEM FLAGS ====================
// #define EVT_RUNNING         (1 << 0)
// #define EVT_CALIB_REQUEST   (1 << 1)
// #define EVT_CALIBRATED      (1 << 2)
// EventGroupHandle_t sysEventGroup;

// bool isSystemReady() {
//     EventBits_t bits = xEventGroupGetBits(sysEventGroup);
//     return (bits & EVT_RUNNING) && (bits & EVT_CALIBRATED) && !(bits & EVT_CALIB_REQUEST);
// }

// // ==================== GLOBAL OBJECTS ====================
// EncoderManager encoderManager;
// AHRS ahrs(SDA_PIN, SCL_PIN, 4000000UL);
// MotionController motionController;

// motionSensorPacket_t ahrsData;
// SemaphoreHandle_t ahrsMutex;
// // pwrStatus_t lastestPwrStatus;
// SemaphoreHandle_t sysPwrMutex;
// bool hardwareInitialized = false;
// uint8_t hardwareSensorStatus = 0;

// SemaphoreHandle_t speedTestSemaphore;
// volatile bool speedTestMode = false;
// volatile bool speedTestRunning = false;
// volatile float speedTestLeftVoltage = 0;
// volatile float speedTestRightVoltage = 0;
// volatile bool speedTestDone = false;

// TaskHandle_t ahrsHandle = NULL;
// TaskHandle_t motionSensorHandle = NULL;
// TaskHandle_t printHandle = NULL;
// TaskHandle_t powerHandle = NULL;
// TaskHandle_t motorHandle = NULL;
// TaskHandle_t motionControllerHandle = NULL;

// // ==================== FUNCTION DECLARATIONS ====================
// bool initAllHardware(uint8_t* errorCode);
// void calibrateMagnetometer2D(int duration);
// void appendSpeedTestLog(const speed_test_log_t &log);
// void dumpSpeedTestLogs();
// void resetSpeedTestLogs();
// void printBufferLogs();

// void ahrsTask(void *pvParameters);
// void powerTask(void *pvParameters);
// void ahrsCalibrationTask(void *pvParameters);
// void motionSensorTask(void *pvParameters);
// void serialTask(void *pvParameters);
// void printTask(void *pvParameters);
// void motorTask(void *pvParameters);
// void speedTestTask(void *pvParameters);
// void motionControllerTask(void *pvParameters);
// void poseEstimatorTask(void *pvParameters);
// void pathPlannerTask(void *pvParameters);
// void squarePathTask(void *pvParameters);   // NEW square planner

// // ==================== TASKS ====================

// // ---------- Square Path (2m × 2m) ----------
// void squarePathTask(void *pvParameters) {
//     while (!isSystemReady()) {
//         vTaskDelay(pdMS_TO_TICKS(100));
//     }
//     // Wait additional 21 seconds to settle after calibration
//     // vTaskDelay(pdMS_TO_TICKS(21000));
//     Serial.println("SquarePath: Starting 2m x 2m square path.");

//     const float SPEED = 0.35f;
//     const float SIDE_LENGTH = 2.0f;           // meters
//     const float TURN_ANGLE_DEG = 90.0f;

//     // Straight duration
//     const uint32_t STRAIGHT_DURATION_MS = (uint32_t)((SIDE_LENGTH / SPEED) * 1000.0f);
//     const uint32_t TURN_DURATION_MS = 2500;   // tune this

//     // Get initial heading (degrees)
//     float currentHeading = 0;
//     {
//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);
//         currentHeading = localData.yaw;
//     }
//     Serial.printf("SquarePath: Start heading = %.2f deg\n", currentHeading);

//     for (int side = 0; side < 4; side++) {
//         // ---- Move straight ----
//         motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
//         motionController.setStraight(SPEED);
//         vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));

//         // ---- Stop and settle ----
//         motionController.setTargetVelocity(0, 0);
//         vTaskDelay(pdMS_TO_TICKS(500));

//         // ---- Turn left (except after last side) ----
//         if (side < 3) {
//             currentHeading += TURN_ANGLE_DEG;
//             if (currentHeading >= 360.0f) currentHeading -= 360.0f;

//             motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
//             motionController.setStraight(0);    // turn in place
//             vTaskDelay(pdMS_TO_TICKS(TURN_DURATION_MS));

//             // Stop after turn
//             motionController.setTargetVelocity(0, 0);
//             vTaskDelay(pdMS_TO_TICKS(500));

//             Serial.printf("SquarePath: Side %d done, new heading %.2f deg\n", side+1, currentHeading);
//         } else {
//             Serial.printf("SquarePath: Side %d done (final).\n", side+1);
//         }
//     }

//     // ---- Hold position with heading lock ----
//     motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
//     motionController.setStraight(0);   // lock heading even if pushed
//     Serial.println("SquarePath: Square complete. Holding heading.");
//     vTaskSuspend(NULL);
// }

// // ---------- Disabled tasks (kept for reference) ----------
// void poseEstimatorTask(void *pvParameters) { for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); } }
// void pathPlannerTask(void *pvParameters) { for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); } }

// // ---------- Motion Controller Task (20 Hz) ----------
// void motionControllerTask(void *pvParameters) {
//     const uint8_t task_period = 50;
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(task_period);
//     CONTROL_DT = task_period / 1000.0f;
//     static uint32_t prevTimestamp_ms = 0;
//     float dt = CONTROL_DT;

//     static float last_yawRate = 0.0f;
//     const float HYST_IN = (DEG_TO_RAD * 0.5f);
//     const float HYST_OUT = (DEG_TO_RAD * 1.0f);
//     static uint32_t lastPrintMs = 0;

//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }

//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);

//         if (prevTimestamp_ms == 0) {
//             dt = CONTROL_DT;
//         } else {
//             uint32_t now_ms = localData.timestamp_ms;
//             uint32_t delta_ms = (now_ms >= prevTimestamp_ms) ? (now_ms - prevTimestamp_ms)
//                                                              : (UINT32_MAX - prevTimestamp_ms + now_ms + 1);
//             dt = (float)delta_ms / 1000.0f;
//             if (dt <= 0.0f || dt > 0.5f) dt = CONTROL_DT;
//         }
//         prevTimestamp_ms = localData.timestamp_ms;

//         float leftTicksAvg  = (float)localData.encoder_ticks[1];
//         float rightTicksAvg = (float)localData.encoder_ticks[2];
//         Serial.printf("left encoder is %f\nRight encoder is %f\n", leftTicksAvg, rightTicksAvg);
//         float yawRad = localData.yaw * DEG_TO_RAD;
//         float yawRateFiltered_rad = localData.yawRateFiltered * DEG_TO_RAD;

//         if (fabsf(yawRateFiltered_rad) < HYST_IN) {
//             yawRateFiltered_rad = 0.0f;
//         } else if (fabsf(yawRateFiltered_rad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) {
//             yawRateFiltered_rad = 0.0f;
//         }
//         last_yawRate = yawRateFiltered_rad;

//         float motorsVolt[2] = {0.0f, 0.0f};
//         motionController.update(leftTicksAvg, rightTicksAvg, yawRad, yawRateFiltered_rad, dt, motorsVolt);

//         setLeftMotorsVoltage(motorsVolt[0]);
//         setRightMotorsVoltage(motorsVolt[1]);

//         bool leftMotorDir  = (motorsVolt[0] >= 0.0f);
//         bool rightMotorDir = (motorsVolt[1] >= 0.0f);
//         encoderManager.setDirection(0, leftMotorDir);
//         encoderManager.setDirection(2, leftMotorDir);
//         encoderManager.setDirection(1, rightMotorDir);
//         encoderManager.setDirection(3, rightMotorDir);

//         uint32_t now = millis();
//         if (now - lastPrintMs >= 1000) {
//             lastPrintMs = now;
//             Serial.printf("MCtrl: dt=%.3f L=%.1f R=%.1f yaw=%.2f yawRate=%.2f V_L=%.2f V_R=%.2f\n",
//                           dt, leftTicksAvg, rightTicksAvg, localData.yaw, localData.yawRateFiltered,
//                           motorsVolt[0], motorsVolt[1]);
//             Serial.flush();
//         }

//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ---------- motionSensorTask ----------
// void motionSensorTask(void *pvParameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(5);
//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         motionSensorPacket_t localData;
//         localData.timestamp_ms = millis();
//         localData.roll = ahrs.getRoll();
//         localData.pitch = ahrs.getPitch();
//         localData.yaw = ahrs.getYaw();
//         localData.yawRate = ahrs.getYawRate();

//         static float filteredYawRate = 0.0f;
//         static bool first = true;
//         const float alpha = 0.15f;
//         if (first) { filteredYawRate = localData.yawRate; first = false; }
//         else filteredYawRate = alpha * localData.yawRate + (1.0f - alpha) * filteredYawRate;
//         localData.yawRateFiltered = filteredYawRate;

//         localData.encoder_ticks[0] = encoderManager.getTicks(0);
//         localData.encoder_ticks[3] = encoderManager.getTicks(3);

//         ahrs.getAccel(localData.accel_g);
//         ahrs.getGyro(localData.gyro_dps);

//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         ahrsData = localData;
//         xSemaphoreGive(ahrsMutex);

//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ---------- powerTask ----------
// void powerTask(void *parameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(20);
//     for(;;) {
//         uint32_t adcSum = 0;
//         for(uint8_t i = 0; i < 5; i++) adcSum += analogRead(BATTERY_PIN);
//         float avgAdc = (float)adcSum / 5;
//         BATTERY_VOLTAGE = (avgAdc / 930) * BATTERY_FULL_VOLT;
//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ---------- ahrsTask ----------
// void ahrsTask(void *pvParameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(5);
//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         ahrs.update();
//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ---------- ahrsCalibrationTask ----------
// void ahrsCalibrationTask(void *pvParameters) {
//     xEventGroupWaitBits(sysEventGroup, EVT_RUNNING, pdFALSE, pdFALSE, portMAX_DELAY);
//     Serial.println("Calibration task started.");
//     xEventGroupSetBits(sysEventGroup, EVT_CALIB_REQUEST);
//     xEventGroupClearBits(sysEventGroup, EVT_CALIBRATED);

//     while (BATTERY_VOLTAGE < 9.0f) vTaskDelay(pdMS_TO_TICKS(10));
//     Serial.println("Battery OK. Starting IMU calibration...");
//     ahrs.calibrateIMU();

//     Serial.println("IMU calibration done. Starting 2D mag calibration...");
//     calibrateMagnetometer2D(13000);
//     Serial.println("Magnetometer calibration done.");

//     Serial.println("Waiting for AHRS to settle...");
//     const float THRESHOLD = 0.1f;
//     const int REQUIRED = 30;
//     int stableCount = 0;
//     float lastYaw = ahrs.getYaw();
//     while (stableCount < REQUIRED) {
//         ahrs.update();
//         float currentYaw = ahrs.getYaw();
//         if (fabs(currentYaw - lastYaw) < THRESHOLD) stableCount++;
//         else stableCount = 0;
//         lastYaw = currentYaw;
//         vTaskDelay(pdMS_TO_TICKS(2));
//     }

//     xEventGroupClearBits(sysEventGroup, EVT_CALIB_REQUEST);
//     xEventGroupSetBits(sysEventGroup, EVT_CALIBRATED);
//     Serial.println("Calibration complete.");

//     vTaskDelay(pdMS_TO_TICKS(1000));
//     if (!speedTestRunning) {
//         speedTestMode = true;
//         xSemaphoreGive(speedTestSemaphore);
//         Serial.println("Auto‑starting speed test.");
//     }
//     vTaskSuspend(NULL);
// }

// // ---------- motorTask (speed test override) ----------
// void motorTask(void *pvParameters) {
//     TickType_t lastWake = xTaskGetTickCount();
//     const TickType_t period = pdMS_TO_TICKS(50);
//     for (;;) {
//         if (!isSystemReady()) {
//             lastWake = xTaskGetTickCount();
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         if (BATTERY_VOLTAGE >= 9.0) {
//             if (speedTestMode) {
//                 bool leftMotorDir  = (speedTestLeftVoltage  >= 0);
//                 bool rightMotorDir = (speedTestRightVoltage >= 0);
//                 setLeftMotorsVoltage(speedTestLeftVoltage);
//                 setRightMotorsVoltage(speedTestRightVoltage);
//                 encoderManager.setDirection(0, leftMotorDir);
//                 encoderManager.setDirection(3, rightMotorDir);
//             } else {
//                 setLeftMotorsVoltage(0);
//                 setRightMotorsVoltage(0);
//             }
//         }
//         vTaskDelayUntil(&lastWake, period);
//     }
// }

// // ---------- speedTestTask (commented but defined) ----------
// void speedTestTask(void *pvParameters) {
//     // ... (keep as previous, unchanged)
// }

// // ---------- printTask ----------
// void printTask(void *pvParameters) {
//     for (;;) {
//         if (!isSystemReady()) {
//             vTaskDelay(pdMS_TO_TICKS(1));
//             continue;
//         }
//         motionSensorPacket_t localData;
//         xSemaphoreTake(ahrsMutex, portMAX_DELAY);
//         localData = ahrsData;
//         xSemaphoreGive(ahrsMutex);
//         printAHRSPacket(localData);
//         vTaskDelay(1000 / portTICK_PERIOD_MS);
//     }
// }

// // ---------- serialTask ----------
// void serialTask(void *pvParameters) {
//     Serial.println("Serial task started.");
//     for (;;) {
//         if (speedTestDone) {
//             Serial.println("test is done - printing logs...");
//             printBufferLogs();
//             Serial.flush();
//             speedTestDone = false;
//         }

//         if (Serial.available()) {
//             String cmd = Serial.readStringUntil('\n');
//             cmd.trim();
//             if (cmd == "dumplog" || cmd == "printlog") {
//                 dumpSpeedTestLogs();
//             }
//             else if (cmd == "resetlog") {
//                 resetSpeedTestLogs();
//             }
//             else if (cmd == "speedtest" && !speedTestRunning) {
//                 speedTestMode = true;
//                 xSemaphoreGive(speedTestSemaphore);
//             }
//             else if (cmd == "showbuffer") {
//                 printBufferLogs();
//             }
//         }
//         vTaskDelay(pdMS_TO_TICKS(200));
//     }
// }

// // ==================== LOG BUFFER FUNCTIONS ====================
// void resetSpeedTestLogs() {
//     logBufferCount = 0;
//     Serial.println("Speed test logs reset (buffer cleared).");
// }

// void appendSpeedTestLog(const speed_test_log_t &log) {
//     if (logBufferCount < MAX_SPEED_TEST_LOGS) {
//         logBuffer[logBufferCount++] = log;
//     } else {
//         Serial.println("Log buffer overflow! Some logs lost.");
//     }
// }

// void printBufferLogs() {
//     Serial.println("==== RAM Buffer Logs ====");
//     Serial.flush();
//     if (logBufferCount == 0) {
//         Serial.println("No logs in buffer.");
//         Serial.println("===========================");
//         Serial.flush();
//         return;
//     }
//     const char* typeStr[] = {"BACK", "FWD", "L_TURN", "R_TURN"};
//     for (uint8_t i = 0; i < logBufferCount; i++) {
//         speed_test_log_t &log = logBuffer[i];
//         uint8_t type = log.isForward & 0x03;
//         Serial.printf("Log %d: %s time=%lu, L_V=%.2f, R_V=%.2f, L_Speed=%.2f, R_Speed=%.2f, YawRate=%.2f\n",
//                       i, typeStr[type],
//                       log.timestamp_ms, log.leftVoltage, log.rightVoltage,
//                       log.leftSpeed, log.rightSpeed, log.yawRate);
//         Serial.flush();
//     }
//     Serial.println("===========================");
//     Serial.flush();
// }

// void dumpSpeedTestLogs() {
//     Serial.println("==== Stored Speed Test Logs ====");
//     if (logBufferCount == 0) {
//         Serial.println("No logs found in RAM buffer.");
//         Serial.println("================================");
//         return;
//     }
//     const char* typeStr[] = {"BACK", "FWD", "L_TURN", "R_TURN"};
//     for (uint8_t i = 0; i < logBufferCount; i++) {
//         speed_test_log_t &log = logBuffer[i];
//         uint8_t type = log.isForward & 0x03;
//         Serial.printf("Log %d: %s time=%lu, L_V=%.2f, R_V=%.2f, L_Speed=%.2f, R_Speed=%.2f, YawRate=%.2f\n",
//                       i, typeStr[type],
//                       log.timestamp_ms, log.leftVoltage, log.rightVoltage,
//                       log.leftSpeed, log.rightSpeed, log.yawRate);
//     }
//     Serial.println("================================");
//     Serial.flush();
// }

// // ==================== SETUP ====================
// void setup() {
//     Serial.begin(115200);
//     delay(2000);

//     // Create mutexes
//     ahrsMutex = xSemaphoreCreateMutex();
//     sysPwrMutex = xSemaphoreCreateMutex();
//     speedTestSemaphore = xSemaphoreCreateBinary();
//     sysEventGroup = xEventGroupCreate();
//     poseMutex = xSemaphoreCreateMutex();
//     plannerMutex = xSemaphoreCreateMutex();
//     finalMutex = xSemaphoreCreateMutex();

//     if (!ahrsMutex || !sysPwrMutex || !speedTestSemaphore || !sysEventGroup ||
//         !poseMutex || !plannerMutex || !finalMutex) {
//         Serial.println("Mutex/EventGroup creation failed!");
//         while (1);
//     }

//     if (initAllHardware(&hardwareSensorStatus)) {
//         hardwareInitialized = true;
//         xEventGroupSetBits(sysEventGroup, EVT_RUNNING);
//     } else {
//         while (1);
//     }

//     // Create tasks
//     xTaskCreate(ahrsTask, "AHRS", 1024, NULL, 5, &ahrsHandle);
//     xTaskCreate(motionSensorTask, "MotionSensor", 1024, NULL, 4, &motionSensorHandle);
//     xTaskCreate(powerTask, "Power", 1024, NULL, 1, &powerHandle);
//     xTaskCreate(motionControllerTask, "MotionCtrl", 2048, NULL, 3, NULL);
//     xTaskCreate(ahrsCalibrationTask, "Calibration", 2048, NULL, 5, NULL);
//     xTaskCreate(serialTask, "Serial", 1024, NULL, 6, NULL);
//     xTaskCreate(printTask, "Print", 2048, NULL, 0, &printHandle);

//     // Start the square path task (priority 2)
//     xTaskCreate(squarePathTask, "SquarePath", 2048, NULL, 2, NULL);

//     // Optional tasks (commented out)
//     // xTaskCreate(motorTask, "Motor", 1024, NULL, 3, &motorHandle);
//     // xTaskCreate(speedTestTask, "SpeedTest", 4096, NULL, 2, NULL);

//     Serial.println("All tasks created. Speed test will auto‑start after calibration.");
//     vTaskStartScheduler();
// }

// void loop() {
//     // Not used
// }

// // ==================== HARDWARE INIT ====================
// bool initAllHardware(uint8_t* errorCode) {
//     pinMode(LED_BUILTIN, OUTPUT);
//     if(!ahrs.begin()) {
//         Serial.println("AHRS initialization failed! Halt.");
//         *errorCode = 1;
//         return false;
//     }
//     Serial.println("IMU and Fusion Library Initialized.");

//     bool initMotors = initMotorDrivers();
//     if(!initMotors) {
//         Serial.println("Motor driver initialization failed");
//         *errorCode = 2;
//         return false;
//     }
//     STMPWMTimer::debug();
//     encoderManager.setDebounceBits(6);
//     if(!encoderManager.addEncoder(ENCODER_PIN_1)) {
//         *errorCode = 3;
//         Serial.println("encoder 1 initialization failed");
//         return false;
//     }
//     if(!encoderManager.addEncoder(ENCODER_PIN_2)) {
//         *errorCode = 3;
//         Serial.println("encoder 2 initialization failed");
//         return false;
//     }
//     if(!encoderManager.addEncoder(ENCODER_PIN_3)) {
//         *errorCode = 3;
//         Serial.println("encoder 3 initialization failed");
//         return false;
//     }
//     if(!encoderManager.addEncoder(ENCODER_PIN_4)) {
//         *errorCode = 3;
//         Serial.println("encoder 4 initialization failed");
//         return false;
//     }
//     encoderManager.setDebounceBits(6);
//     if(!encoderManager.begin(5000, TIM2)) {
//         Serial.println("Encoder manager failed");
//         *errorCode = 3;
//         return false;
//     }
//     encoderManager.printDebugInfo();
//     return true;
// }

// // ==================== FIXED MAG CALIBRATION ====================
// void calibrateMagnetometer2D(int duration) {
//     Serial.println("2D Mag Cal: Spin robot 360° slowly in place...");
//     ahrs.mag.startCalibration();

//     const int stepDelayMs = 200;
//     const int halfDuration = duration / 2;
//     int steps = halfDuration / stepDelayMs;
//     if (steps < 1) steps = 1;

//     float voltage = 6.3;

//     // ---- First half: clockwise ----
//     Serial.println("Cal: Spinning clockwise...");
//     for (int i = 0; i < steps; i++) {
//         ahrs.mag.updateCalibration();
//         int leftVoltage = voltage;
//         int rightVoltage = -voltage;
//         bool leftMotorDir = (leftVoltage >= 0);
//         bool rightMotorDir = (rightVoltage >= 0);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         encoderManager.setDirection(0, leftMotorDir);
//         encoderManager.setDirection(1, leftMotorDir);
//         encoderManager.setDirection(2, rightMotorDir);
//         encoderManager.setDirection(3, rightMotorDir);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
//     }
//     encoderManager.printAllTicks();
//     setLeftMotorsVoltage(0);
//     setRightMotorsVoltage(0);
//     vTaskDelay(pdMS_TO_TICKS(500));

//     // ---- Second half: counter‑clockwise ----
//     Serial.println("Cal: Spinning counter‑clockwise...");
//     for (int i = 0; i < steps; i++) {
//         ahrs.mag.updateCalibration();
//         int leftVoltage = -voltage;
//         int rightVoltage = voltage;
//         bool leftMotorDir = (leftVoltage >= 0);
//         bool rightMotorDir = (rightVoltage >= 0);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         encoderManager.setDirection(0, leftMotorDir);
//         encoderManager.setDirection(1, leftMotorDir);
//         encoderManager.setDirection(2, rightMotorDir);
//         encoderManager.setDirection(3, rightMotorDir);
//         setLeftMotorsVoltage(leftVoltage);
//         setRightMotorsVoltage(rightVoltage);
//         vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
//     }
//     setLeftMotorsVoltage(0);
//     setRightMotorsVoltage(0);
//     encoderManager.printAllTicks();
//     vTaskDelay(pdMS_TO_TICKS(500));

//     ahrs.mag.endCalibration();
//     encoderManager.printAllTicks();
//     encoderManager.resetAllTicks();
//     encoderManager.setDirection(0, 1);
//     encoderManager.setDirection(1, 1);
//     encoderManager.setDirection(2, 1);
//     encoderManager.setDirection(3, 1);
//     Serial.println("Mag Calibration done.");
//     encoderManager.printDebugInfo();
// }

#include "RobotConfig.h"
#include "AHRS.h"
#include <task.h>
#include <EncoderManager.h>
#include "motor_control.h"
#include "MotionController.h"
#include "communications.h"
#include "comm_protocol.h"
#include <event_groups.h>
#include "Wire.h"

extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    Serial.print("STACK OVERFLOW in ");
    Serial.println(pcTaskName);
    while (1);
}

// ==================== POSE ESTIMATOR DATA (not used, kept) ====================
struct Pose {
    float x;          // meters
    float y;          // meters
    float theta;      // radians (from IMU)
    uint32_t timestamp_ms;
};
Pose currentPose;
SemaphoreHandle_t poseMutex;

// ==================== PLANNER COMMAND ====================
struct PlannerCommand {
    float linear;
    float angular;
    float heading_deg;
    bool valid;
    uint32_t timestamp_ms;
};
PlannerCommand plannerCmd;
SemaphoreHandle_t plannerMutex;

// ==================== FINAL COMMAND (not used) ====================
struct FinalCommand {
    float linear;
    float angular;
    uint8_t mode;
    uint32_t timestamp_ms;
};
FinalCommand finalCmd;
SemaphoreHandle_t finalMutex;

// ==================== SPEED TEST LOG STRUCT ====================
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    float leftVoltage;
    float rightVoltage;
    float leftSpeed;
    float rightSpeed;
    float yawRate;
    uint8_t isForward;
} speed_test_log_t;

#define MAX_SPEED_TEST_LOGS  64
speed_test_log_t logBuffer[MAX_SPEED_TEST_LOGS];
uint8_t logBufferCount = 0;

// ==================== EVENT GROUP & SYSTEM FLAGS ====================
#define EVT_RUNNING         (1 << 0)
#define EVT_CALIB_REQUEST   (1 << 1)
#define EVT_CALIBRATED      (1 << 2)
EventGroupHandle_t sysEventGroup;

bool isSystemReady() {
    EventBits_t bits = xEventGroupGetBits(sysEventGroup);
    return (bits & EVT_RUNNING) && (bits & EVT_CALIBRATED) && !(bits & EVT_CALIB_REQUEST);
}

// ==================== GLOBAL OBJECTS ====================
EncoderManager encoderManager;
AHRS ahrs(SDA_PIN, SCL_PIN, 4000000UL);
MotionController motionController;

motionSensorPacket_t ahrsData;
SemaphoreHandle_t ahrsMutex;
// pwrStatus_t lastestPwrStatus;
SemaphoreHandle_t sysPwrMutex;
bool hardwareInitialized = false;
uint8_t hardwareSensorStatus = 0;

SemaphoreHandle_t speedTestSemaphore;
volatile bool speedTestMode = false;
volatile bool speedTestRunning = false;
volatile float speedTestLeftVoltage = 0;
volatile float speedTestRightVoltage = 0;
volatile bool speedTestDone = false;

TaskHandle_t ahrsHandle = NULL;
TaskHandle_t motionSensorHandle = NULL;
TaskHandle_t printHandle = NULL;
TaskHandle_t powerHandle = NULL;
TaskHandle_t motorHandle = NULL;
TaskHandle_t motionControllerHandle = NULL;

// ==================== FUNCTION DECLARATIONS ====================
bool initAllHardware(uint8_t* errorCode);
void calibrateMagnetometer2D(int duration);
void appendSpeedTestLog(const speed_test_log_t &log);
void dumpSpeedTestLogs();
void resetSpeedTestLogs();
void printBufferLogs();

void ahrsTask(void *pvParameters);
void powerTask(void *pvParameters);
void ahrsCalibrationTask(void *pvParameters);
void motionSensorTask(void *pvParameters);
void serialTask(void *pvParameters);
void printTask(void *pvParameters);
void motorTask(void *pvParameters);
void speedTestTask(void *pvParameters);
void motionControllerTask(void *pvParameters);
void poseEstimatorTask(void *pvParameters);
void pathPlannerTask(void *pvParameters);
void lShapePathTask(void *pvParameters);   // NEW L‑shape planner

// ==================== TASKS ====================

// ---------- L‑Shape Path (using setStraight for both moving & turning) ----------
void lShapePathTask(void *pvParameters) {
    // Wait for system ready
    while (!isSystemReady()) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    // Wait additional 3 seconds to settle after calibration
    vTaskDelay(pdMS_TO_TICKS(3000));
    Serial.println("LShapePath: Starting L‑shape path.");

    // ---- Parameters ----
    const float SPEED = 0.35f;               // m/s (increased from 0.25)
    const float STRAIGHT_DURATION_MS = 3000; // time for each straight leg (adjust for distance)
    const float TURN_DURATION_MS = 2000;     // time to turn 90° (tune based on your robot)
    const float TURN_ANGLE_DEG = 90.0f;      // turn left 90°

    // Get current heading (degrees)
    float currentHeading = 0;
    {
        motionSensorPacket_t localData;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        localData = ahrsData;
        xSemaphoreGive(ahrsMutex);
        currentHeading = localData.yaw;
    }

    // ---- Step 1: Move forward (first leg) ----
    // Lock current heading and set forward speed
    motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
    motionController.setStraight(SPEED);
    vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));

    // ---- Step 2: Stop and settle ----
    motionController.setTargetVelocity(0, 0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // ---- Step 3: Turn left 90° ----
    currentHeading += TURN_ANGLE_DEG;
    if (currentHeading >= 360.0f) currentHeading -= 360.0f;
    // Update heading setpoint and turn in place (speed = 0)
    motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
    motionController.setStraight(0);
    vTaskDelay(pdMS_TO_TICKS(TURN_DURATION_MS));

    // ---- Step 4: Stop and settle again ----
    motionController.setTargetVelocity(0, 0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // ---- Step 5: Move forward (second leg) ----
    motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
    motionController.setStraight(SPEED);
    vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));

    // ---- Step 6: Final stop ----
    motionController.setTargetVelocity(0, 0);
    Serial.println("LShapePath: L‑shape complete.");
    vTaskSuspend(NULL);
}

// ---------- Disabled tasks (kept for reference) ----------
void poseEstimatorTask(void *pvParameters) { for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); } }
void pathPlannerTask(void *pvParameters) { for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); } }

// ---------- Motion Controller Task (20 Hz) ----------
void motionControllerTask(void *pvParameters) {
    const uint8_t task_period = 50;
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(task_period);
    CONTROL_DT = task_period / 1000.0f;
    static uint32_t prevTimestamp_ms = 0;
    float dt = CONTROL_DT;

    static float last_yawRate = 0.0f;
    const float HYST_IN = (DEG_TO_RAD * 0.5f);
    const float HYST_OUT = (DEG_TO_RAD * 1.0f);
    static uint32_t lastPrintMs = 0;

    for (;;) {
        if (!isSystemReady()) {
            lastWake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        motionSensorPacket_t localData;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        localData = ahrsData;
        xSemaphoreGive(ahrsMutex);

        if (prevTimestamp_ms == 0) {
            dt = CONTROL_DT;
        } else {
            uint32_t now_ms = localData.timestamp_ms;
            uint32_t delta_ms = (now_ms >= prevTimestamp_ms) ? (now_ms - prevTimestamp_ms)
                                                             : (UINT32_MAX - prevTimestamp_ms + now_ms + 1);
            dt = (float)delta_ms / 1000.0f;
            if (dt <= 0.0f || dt > 0.5f) dt = CONTROL_DT;
        }
        prevTimestamp_ms = localData.timestamp_ms;

        float leftTicksAvg  = (float)localData.encoder_ticks[0];
        float rightTicksAvg = (float)localData.encoder_ticks[3];
        float yawRad = localData.yaw * DEG_TO_RAD;
        float yawRateFiltered_rad = localData.yawRateFiltered * DEG_TO_RAD;

        if (fabsf(yawRateFiltered_rad) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        } else if (fabsf(yawRateFiltered_rad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        }
        last_yawRate = yawRateFiltered_rad;

        // Directly call update – the motion controller uses internal targets set by API calls
        float motorsVolt[2] = {0.0f, 0.0f};
        motionController.update(leftTicksAvg, rightTicksAvg, yawRad, yawRateFiltered_rad, dt, motorsVolt);

        setLeftMotorsVoltage(motorsVolt[0]);
        setRightMotorsVoltage(motorsVolt[1]);

        bool leftMotorDir  = (motorsVolt[0] >= 0.0f);
        bool rightMotorDir = (motorsVolt[1] >= 0.0f);
        encoderManager.setDirection(0, leftMotorDir);
        encoderManager.setDirection(2, leftMotorDir);
        encoderManager.setDirection(1, rightMotorDir);
        encoderManager.setDirection(3, rightMotorDir);

        uint32_t now = millis();
        if (now - lastPrintMs >= 1000) {
            lastPrintMs = now;
            Serial.printf("MCtrl: dt=%.3f L=%.1f R=%.1f yaw=%.2f yawRate=%.2f V_L=%.2f V_R=%.2f\n",
                          dt, leftTicksAvg, rightTicksAvg, localData.yaw, localData.yawRateFiltered,
                          motorsVolt[0], motorsVolt[1]);
            Serial.flush();
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------- Existing Tasks (unchanged) ----------
void motionSensorTask(void *pvParameters) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(5);
    for (;;) {
        if (!isSystemReady()) {
            lastWake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        motionSensorPacket_t localData;
        localData.timestamp_ms = millis();
        localData.roll = ahrs.getRoll();
        localData.pitch = ahrs.getPitch();
        localData.yaw = ahrs.getYaw();
        localData.yawRate = ahrs.getYawRate();

        static float filteredYawRate = 0.0f;
        static bool first = true;
        const float alpha = 0.15f;
        if (first) { filteredYawRate = localData.yawRate; first = false; }
        else filteredYawRate = alpha * localData.yawRate + (1.0f - alpha) * filteredYawRate;
        localData.yawRateFiltered = filteredYawRate;

        localData.encoder_ticks[0] = encoderManager.getTicks(0);
        localData.encoder_ticks[3] = encoderManager.getTicks(3);

        ahrs.getAccel(localData.accel_g);
        ahrs.getGyro(localData.gyro_dps);

        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        ahrsData = localData;
        xSemaphoreGive(ahrsMutex);

        vTaskDelayUntil(&lastWake, period);
    }
}

void powerTask(void *parameters) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);
    for(;;) {
        uint32_t adcSum = 0;
        for(uint8_t i = 0; i < 5; i++) adcSum += analogRead(BATTERY_PIN);
        float avgAdc = (float)adcSum / 5;
        BATTERY_VOLTAGE = (avgAdc / 930) * BATTERY_FULL_VOLT;
        vTaskDelayUntil(&lastWake, period);
    }
}

void ahrsTask(void *pvParameters) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(5);
    for (;;) {
        if (!isSystemReady()) {
            lastWake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        ahrs.update();
        vTaskDelayUntil(&lastWake, period);
    }
}

void ahrsCalibrationTask(void *pvParameters) {
    xEventGroupWaitBits(sysEventGroup, EVT_RUNNING, pdFALSE, pdFALSE, portMAX_DELAY);
    Serial.println("Calibration task started.");
    xEventGroupSetBits(sysEventGroup, EVT_CALIB_REQUEST);
    xEventGroupClearBits(sysEventGroup, EVT_CALIBRATED);

    while (BATTERY_VOLTAGE < 9.0f) vTaskDelay(pdMS_TO_TICKS(10));
    Serial.println("Battery OK. Starting IMU calibration...");
    ahrs.calibrateIMU();

    Serial.println("IMU calibration done. Starting 2D mag calibration...");
    calibrateMagnetometer2D(13000);
    Serial.println("Magnetometer calibration done.");

    Serial.println("Waiting for AHRS to settle...");
    const float THRESHOLD = 0.1f;
    const int REQUIRED = 30;
    int stableCount = 0;
    float lastYaw = ahrs.getYaw();
    while (stableCount < REQUIRED) {
        ahrs.update();
        float currentYaw = ahrs.getYaw();
        if (fabs(currentYaw - lastYaw) < THRESHOLD) stableCount++;
        else stableCount = 0;
        lastYaw = currentYaw;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    xEventGroupClearBits(sysEventGroup, EVT_CALIB_REQUEST);
    xEventGroupSetBits(sysEventGroup, EVT_CALIBRATED);
    Serial.println("Calibration complete.");

    vTaskDelay(pdMS_TO_TICKS(1000));
    if (!speedTestRunning) {
        speedTestMode = true;
        xSemaphoreGive(speedTestSemaphore);
        Serial.println("Auto‑starting speed test.");
    }
    vTaskSuspend(NULL);
}

void motorTask(void *pvParameters) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(50);
    for (;;) {
        if (!isSystemReady()) {
            lastWake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        if (BATTERY_VOLTAGE >= 9.0) {
            if (speedTestMode) {
                bool leftMotorDir  = (speedTestLeftVoltage  >= 0);
                bool rightMotorDir = (speedTestRightVoltage >= 0);
                setLeftMotorsVoltage(speedTestLeftVoltage);
                setRightMotorsVoltage(speedTestRightVoltage);
                encoderManager.setDirection(0, leftMotorDir);
                encoderManager.setDirection(3, rightMotorDir);
            } else {
                setLeftMotorsVoltage(0);
                setRightMotorsVoltage(0);
            }
        }
        vTaskDelayUntil(&lastWake, period);
    }
}

// ==================== SPEED TEST TASK ====================
void speedTestTask(void *pvParameters) {
    const float voltageSteps[] = {2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 11.5};
    const int runTimeMs = 1000;
    const int settleTimeMs = 2000;
    const int numSteps = sizeof(voltageSteps) / sizeof(voltageSteps[0]);

    for (;;) {
        if (!isSystemReady()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        xSemaphoreTake(speedTestSemaphore, portMAX_DELAY);

        if (speedTestMode) {
            speedTestRunning = true;
            speedTestDone = false;
            Serial.println("TEST_START");
            resetSpeedTestLogs();

            speed_test_log_t log;

            for (uint8_t i = 0; i < numSteps; i++) {
                float voltage = voltageSteps[i];

                // ---- Forward ----
                speedTestLeftVoltage = voltage;
                speedTestRightVoltage = voltage;
                Serial.printf("FORWARD,%.2f\n", voltage);

                int32_t initLeft = encoderManager.getTicks(0);
                int32_t initRight = encoderManager.getTicks(3);
                float yaw_start;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_start = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                TickType_t xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeft = encoderManager.getTicks(0);
                int32_t finalRight = encoderManager.getTicks(3);
                float yaw_end;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_end = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                speedTestLeftVoltage = 0;
                speedTestRightVoltage = 0;

                float dt = runTimeMs / 1000.0f;
                float leftSpeed = (finalLeft - initLeft) / dt;
                float rightSpeed = (finalRight - initRight) / dt;
                float yawRate_dps = (yaw_end - yaw_start) / dt;

                log.timestamp_ms = millis();
                log.leftVoltage = voltage;
                log.rightVoltage = voltage;
                log.leftSpeed = leftSpeed;
                log.rightSpeed = rightSpeed;
                log.yawRate = yawRate_dps;
                log.isForward = 1;
                Serial.printf("FWD_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                              log.leftVoltage, log.rightVoltage,
                              log.leftSpeed, log.rightSpeed, log.yawRate);
                appendSpeedTestLog(log);
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(settleTimeMs));

                // ---- Backward ----
                speedTestLeftVoltage = -voltage;
                speedTestRightVoltage = -voltage;
                Serial.printf("BACKWARD,%.2f\n", voltage);

                int32_t initLeftB = encoderManager.getTicks(0);
                int32_t initRightB = encoderManager.getTicks(3);
                float yaw_startB;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_startB = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeftB = encoderManager.getTicks(0);
                int32_t finalRightB = encoderManager.getTicks(3);
                float yaw_endB;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_endB = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                speedTestLeftVoltage = 0;
                speedTestRightVoltage = 0;

                float leftSpeedB = (finalLeftB - initLeftB) / dt;
                float rightSpeedB = (finalRightB - initRightB) / dt;
                float yawRateB = (yaw_endB - yaw_startB) / dt;

                log.timestamp_ms = millis();
                log.leftVoltage = -voltage;
                log.rightVoltage = -voltage;
                log.leftSpeed = leftSpeedB;
                log.rightSpeed = rightSpeedB;
                log.yawRate = yawRateB;
                log.isForward = 0;
                Serial.printf("BACK_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                              log.leftVoltage, log.rightVoltage,
                              log.leftSpeed, log.rightSpeed, log.yawRate);
                appendSpeedTestLog(log);
                vTaskDelay(pdMS_TO_TICKS(settleTimeMs));
            }

            // Turn tests
            for (uint8_t i = 0; i < numSteps; i++) {
                float voltage = voltageSteps[i];

                // Left turn
                speedTestLeftVoltage = -voltage;
                speedTestRightVoltage = voltage;
                Serial.printf("TURN_LEFT,%.2f\n", voltage);

                int32_t initLeft = encoderManager.getTicks(0);
                int32_t initRight = encoderManager.getTicks(3);
                float yaw_start;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_start = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                TickType_t xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeft = encoderManager.getTicks(0);
                int32_t finalRight = encoderManager.getTicks(3);
                float yaw_end;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_end = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                speedTestLeftVoltage = 0;
                speedTestRightVoltage = 0;

                float dt = runTimeMs / 1000.0f;
                float leftSpeed = (finalLeft - initLeft) / dt;
                float rightSpeed = (finalRight - initRight) / dt;
                float yawRate_dps = (yaw_end - yaw_start) / dt;

                log.timestamp_ms = millis();
                log.leftVoltage = -voltage;
                log.rightVoltage = voltage;
                log.leftSpeed = leftSpeed;
                log.rightSpeed = rightSpeed;
                log.yawRate = yawRate_dps;
                log.isForward = 2;
                Serial.printf("TURN_LEFT_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                              log.leftVoltage, log.rightVoltage,
                              log.leftSpeed, log.rightSpeed, log.yawRate);
                appendSpeedTestLog(log);
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(settleTimeMs));

                // Right turn
                speedTestLeftVoltage = voltage;
                speedTestRightVoltage = -voltage;
                Serial.printf("TURN_RIGHT,%.2f\n", voltage);

                int32_t initLeftR = encoderManager.getTicks(0);
                int32_t initRightR = encoderManager.getTicks(3);
                float yaw_startR;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_startR = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeftR = encoderManager.getTicks(0);
                int32_t finalRightR = encoderManager.getTicks(3);
                float yaw_endR;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_endR = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                speedTestLeftVoltage = 0;
                speedTestRightVoltage = 0;

                float leftSpeedR = (finalLeftR - initLeftR) / dt;
                float rightSpeedR = (finalRightR - initRightR) / dt;
                float yawRateR = (yaw_endR - yaw_startR) / dt;

                log.timestamp_ms = millis();
                log.leftVoltage = voltage;
                log.rightVoltage = -voltage;
                log.leftSpeed = leftSpeedR;
                log.rightSpeed = rightSpeedR;
                log.yawRate = yawRateR;
                log.isForward = 3;
                Serial.printf("TURN_RIGHT_RESULT,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                              log.leftVoltage, log.rightVoltage,
                              log.leftSpeed, log.rightSpeed, log.yawRate);
                appendSpeedTestLog(log);
                vTaskDelay(pdMS_TO_TICKS(settleTimeMs));
            }

            speedTestDone = true;
            printBufferLogs();
            speedTestMode = false;
            speedTestRunning = false;
            speedTestLeftVoltage = 0;
            speedTestRightVoltage = 0;
            Serial.println("TEST_END");
        }
    }
}

// ==================== PRINT TASK ====================
void printTask(void *pvParameters) {
    for (;;) {
        if (!isSystemReady()) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        motionSensorPacket_t localData;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        localData = ahrsData;
        xSemaphoreGive(ahrsMutex);
        printAHRSPacket(localData);
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}

// ==================== SERIAL COMMAND TASK ====================
void serialTask(void *pvParameters) {
    Serial.println("Serial task started.");
    for (;;) {
        if (speedTestDone) {
            Serial.println("test is done - printing logs...");
            printBufferLogs();
            Serial.flush();
            speedTestDone = false;
        }

        if (Serial.available()) {
            String cmd = Serial.readStringUntil('\n');
            cmd.trim();
            if (cmd == "dumplog" || cmd == "printlog") {
                dumpSpeedTestLogs();
            }
            else if (cmd == "resetlog") {
                resetSpeedTestLogs();
            }
            else if (cmd == "speedtest" && !speedTestRunning) {
                speedTestMode = true;
                xSemaphoreGive(speedTestSemaphore);
            }
            else if (cmd == "showbuffer") {
                printBufferLogs();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// ==================== LOG BUFFER FUNCTIONS ====================
void resetSpeedTestLogs() {
    logBufferCount = 0;
    Serial.println("Speed test logs reset (buffer cleared).");
}

void appendSpeedTestLog(const speed_test_log_t &log) {
    if (logBufferCount < MAX_SPEED_TEST_LOGS) {
        logBuffer[logBufferCount++] = log;
    } else {
        Serial.println("Log buffer overflow! Some logs lost.");
    }
}

void printBufferLogs() {
    Serial.println("==== RAM Buffer Logs ====");
    Serial.flush();
    if (logBufferCount == 0) {
        Serial.println("No logs in buffer.");
        Serial.println("===========================");
        Serial.flush();
        return;
    }
    const char* typeStr[] = {"BACK", "FWD", "L_TURN", "R_TURN"};
    for (uint8_t i = 0; i < logBufferCount; i++) {
        speed_test_log_t &log = logBuffer[i];
        uint8_t type = log.isForward & 0x03;
        Serial.printf("Log %d: %s time=%lu, L_V=%.2f, R_V=%.2f, L_Speed=%.2f, R_Speed=%.2f, YawRate=%.2f\n",
                      i, typeStr[type],
                      log.timestamp_ms, log.leftVoltage, log.rightVoltage,
                      log.leftSpeed, log.rightSpeed, log.yawRate);
        Serial.flush();
    }
    Serial.println("===========================");
    Serial.flush();
}

void dumpSpeedTestLogs() {
    Serial.println("==== Stored Speed Test Logs ====");
    if (logBufferCount == 0) {
        Serial.println("No logs found in RAM buffer.");
        Serial.println("================================");
        return;
    }
    const char* typeStr[] = {"BACK", "FWD", "L_TURN", "R_TURN"};
    for (uint8_t i = 0; i < logBufferCount; i++) {
        speed_test_log_t &log = logBuffer[i];
        uint8_t type = log.isForward & 0x03;
        Serial.printf("Log %d: %s time=%lu, L_V=%.2f, R_V=%.2f, L_Speed=%.2f, R_Speed=%.2f, YawRate=%.2f\n",
                      i, typeStr[type],
                      log.timestamp_ms, log.leftVoltage, log.rightVoltage,
                      log.leftSpeed, log.rightSpeed, log.yawRate);
    }
    Serial.println("================================");
    Serial.flush();
}

// ==================== SETUP ====================
void setup() {
    Serial.begin(115200);
    delay(2000);

    // Create mutexes
    ahrsMutex = xSemaphoreCreateMutex();
    sysPwrMutex = xSemaphoreCreateMutex();
    speedTestSemaphore = xSemaphoreCreateBinary();
    sysEventGroup = xEventGroupCreate();
    poseMutex = xSemaphoreCreateMutex();
    plannerMutex = xSemaphoreCreateMutex();
    finalMutex = xSemaphoreCreateMutex();

    if (!ahrsMutex || !sysPwrMutex || !speedTestSemaphore || !sysEventGroup ||
        !poseMutex || !plannerMutex || !finalMutex) {
        Serial.println("Mutex/EventGroup creation failed!");
        while (1);
    }

    if (initAllHardware(&hardwareSensorStatus)) {
        hardwareInitialized = true;
        xEventGroupSetBits(sysEventGroup, EVT_RUNNING);
    } else {
        while (1);
    }

    // Create tasks
    xTaskCreate(ahrsTask, "AHRS", 1024, NULL, 5, &ahrsHandle);
    xTaskCreate(motionSensorTask, "MotionSensor", 1024, NULL, 4, &motionSensorHandle);
    xTaskCreate(powerTask, "Power", 1024, NULL, 1, &powerHandle);
    xTaskCreate(motionControllerTask, "MotionCtrl", 2048, NULL, 3, NULL);
    xTaskCreate(ahrsCalibrationTask, "Calibration", 2048, NULL, 5, NULL);
    xTaskCreate(serialTask, "Serial", 1024, NULL, 6, NULL);
    xTaskCreate(printTask, "Print", 2048, NULL, 0, &printHandle);

    // Start the L‑shape path task (priority 2)
    xTaskCreate(lShapePathTask, "LShape", 2048, NULL, 2, NULL);

    // Disabled tasks (kept for reference)
    // xTaskCreate(poseEstimatorTask, "PoseEst", 1024, NULL, 3, NULL);
    // xTaskCreate(pathPlannerTask, "Planner", 2048, NULL, 2, NULL);
    // xTaskCreate(motorTask, "Motor", 1024, NULL, 3, &motorHandle);
    // xTaskCreate(speedTestTask, "SpeedTest", 4096, NULL, 2, NULL);

    Serial.println("All tasks created. Speed test will auto‑start after calibration.");
    vTaskStartScheduler();
}

void loop() {
    // Not used
}

// ==================== HARDWARE INIT ====================
bool initAllHardware(uint8_t* errorCode) {
    pinMode(LED_BUILTIN, OUTPUT);
    if(!ahrs.begin()) {
        Serial.println("AHRS initialization failed! Halt.");
        *errorCode = 1;
        return false;
    }
    Serial.println("IMU and Fusion Library Initialized.");

    bool initMotors = initMotorDrivers();
    if(!initMotors) {
        Serial.println("Motor driver initialization failed");
        *errorCode = 2;
        return false;
    }
    STMPWMTimer::debug();
    encoderManager.setDebounceBits(6);
    if(!encoderManager.addEncoder(ENCODER_PIN_1)) {
        *errorCode = 3;
        Serial.println("encoder 1 initialization failed");
        return false;
    }
    if(!encoderManager.addEncoder(ENCODER_PIN_2)) {
        *errorCode = 3;
        Serial.println("encoder 2 initialization failed");
        return false;
    }
    if(!encoderManager.addEncoder(ENCODER_PIN_3)) {
        *errorCode = 3;
        Serial.println("encoder 3 initialization failed");
        return false;
    }
    if(!encoderManager.addEncoder(ENCODER_PIN_4)) {
        *errorCode = 3;
        Serial.println("encoder 4 initialization failed");
        return false;
    }
    encoderManager.setDebounceBits(6);
    if(!encoderManager.begin(5000, TIM2)) {
        Serial.println("Encoder manager failed");
        *errorCode = 3;
        return false;
    }
    encoderManager.printDebugInfo();
    return true;
}

// ==================== FIXED MAG CALIBRATION ====================
void calibrateMagnetometer2D(int duration) {
    Serial.println("2D Mag Cal: Spin robot 360° slowly in place...");
    ahrs.mag.startCalibration();

    const int stepDelayMs = 200;
    const int halfDuration = duration / 2;
    int steps = halfDuration / stepDelayMs;
    if (steps < 1) steps = 1;

    float voltage = 6.3;

    // ---- First half: clockwise ----
    Serial.println("Cal: Spinning clockwise...");
    for (int i = 0; i < steps; i++) {
        ahrs.mag.updateCalibration();
        int leftVoltage = -voltage;
        int rightVoltage = voltage;
        bool leftMotorDir = (leftVoltage >= 0);
        bool rightMotorDir = (rightVoltage >= 0);
        setLeftMotorsVoltage(leftVoltage);
        setRightMotorsVoltage(rightVoltage);
        encoderManager.setDirection(0, leftMotorDir);
        encoderManager.setDirection(1, leftMotorDir);
        encoderManager.setDirection(2, rightMotorDir);
        encoderManager.setDirection(3, rightMotorDir);
        setLeftMotorsVoltage(leftVoltage);
        setRightMotorsVoltage(rightVoltage);
        vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
    }
    setLeftMotorsVoltage(0);
    setRightMotorsVoltage(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // ---- Second half: counter‑clockwise ----
    Serial.println("Cal: Spinning counter‑clockwise...");
    for (int i = 0; i < steps; i++) {
        ahrs.mag.updateCalibration();
        int leftVoltage = voltage;
        int rightVoltage = -voltage;
        bool leftMotorDir = (leftVoltage >= 0);
        bool rightMotorDir = (rightVoltage >= 0);
        setLeftMotorsVoltage(leftVoltage);
        setRightMotorsVoltage(rightVoltage);
        encoderManager.setDirection(0, leftMotorDir);
        encoderManager.setDirection(1, leftMotorDir);
        encoderManager.setDirection(2, rightMotorDir);
        encoderManager.setDirection(3, rightMotorDir);
        setLeftMotorsVoltage(leftVoltage);
        setRightMotorsVoltage(rightVoltage);
        vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
    }
    setLeftMotorsVoltage(0);
    setRightMotorsVoltage(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    ahrs.mag.endCalibration();
    encoderManager.printAllTicks();
    encoderManager.resetAllTicks();
    encoderManager.setDirection(0, 1);
    encoderManager.setDirection(1, 1);
    encoderManager.setDirection(2, 1);
    encoderManager.setDirection(3, 1);
    Serial.println("Mag Calibration done.");
    encoderManager.printDebugInfo();
}