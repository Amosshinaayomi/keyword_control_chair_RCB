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
    float x;
    float y;
    float theta;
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


// Joystick active start position
#define stick_f_active_val (127 - 32)
#define stick_b_active_val (127 + 32)
#define stick_r_active_val (127 + 32)
#define stick_l_active_val (127 - 32)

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
void squarePathTask(void *pvParameters);   // NEW square planner

// ==================== TASKS ====================

// ---------- Square Path (2m × 2m) ----------
void squarePathTask(void *pvParameters) {
    while (!isSystemReady()) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    // Wait additional 21 seconds to settle after calibration
    // vTaskDelay(pdMS_TO_TICKS(21000));
    Serial.println("SquarePath: Starting 2m x 2m square path.");

    const float SPEED = 0.35f;
    const float SIDE_LENGTH = 2.0f;           // meters
    const float TURN_ANGLE_DEG = 90.0f;

    // Straight duration
    const uint32_t STRAIGHT_DURATION_MS = (uint32_t)((SIDE_LENGTH / SPEED) * 1000.0f);
    const uint32_t TURN_DURATION_MS = 2500;   // tune this

    // Get initial heading (degrees)
    float currentHeading = 0;
    {
        motionSensorPacket_t localData;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        localData = ahrsData;
        xSemaphoreGive(ahrsMutex);
        currentHeading = localData.yaw;
    }
    Serial.printf("SquarePath: Start heading = %.2f deg\n", currentHeading);

    for (int side = 0; side < 4; side++) {
        // ---- Move straight ----
        motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
        motionController.setStraight(SPEED);
        vTaskDelay(pdMS_TO_TICKS(STRAIGHT_DURATION_MS));

        // ---- Stop and settle ----
        motionController.setTargetVelocity(0, 0);
        vTaskDelay(pdMS_TO_TICKS(500));

        // ---- Turn left (except after last side) ----
        if (side < 3) {
            currentHeading += TURN_ANGLE_DEG;
            if (currentHeading >= 360.0f) currentHeading -= 360.0f;

            motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
            motionController.setStraight(0);    // turn in place
            vTaskDelay(pdMS_TO_TICKS(TURN_DURATION_MS));

            // Stop after turn
            motionController.setTargetVelocity(0, 0);
            vTaskDelay(pdMS_TO_TICKS(500));

            Serial.printf("SquarePath: Side %d done, new heading %.2f deg\n", side+1, currentHeading);
        } else {
            Serial.printf("SquarePath: Side %d done (final).\n", side+1);
        }
    }

    // ---- Hold position with heading lock ----
    motionController.setHeadingSetpoint(currentHeading * DEG_TO_RAD, true);
    motionController.setStraight(0);   // lock heading even if pushed
    Serial.println("SquarePath: Square complete. Holding heading.");
    vTaskSuspend(NULL);
}

// ---------- Disabled tasks (kept for reference) ----------
void poseEstimatorTask(void *pvParameters) { for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); } }
void pathPlannerTask(void *pvParameters) { for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); } }

// ---------- Motion Controller Task (20 Hz) ----------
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

    // State variables for heading lock management
    static bool headingInitialized = false;
    static bool lastCmdWasAngular = false;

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

        // Encoder values (kept for future use / direction setting)
        float leftTicksAvg  = (float)localData.encoder_ticks[1];   // physically left motor encoder
        float rightTicksAvg = (float)localData.encoder_ticks[2];  // physically right motor encoder

        float yawRad = localData.yaw * DEG_TO_RAD;
        float yawRateFiltered_rad = localData.yawRateFiltered * DEG_TO_RAD;

        if (fabsf(yawRateFiltered_rad) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        } else if (fabsf(yawRateFiltered_rad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        }
        last_yawRate = yawRateFiltered_rad;

        // ---- Initial heading lock after calibration ----
        if (!headingInitialized) {
            motionController.setHeadingSetpoint(yawRad, true);
            motionController.setStraight(0);
            headingInitialized = true;
            lastCmdWasAngular = false;
            Serial.println("Heading locked to current yaw after calibration.");
        }

        // ---- Manual command handling (single-command priority) ----
        ManualCommand cmd;
        xSemaphoreTake(manualMutex, portMAX_DELAY);
        cmd = manualCmd;
        xSemaphoreGive(manualMutex);

        if (fabs(cmd.angular) > 0.01f) {
            // Pure rotation
            if (!lastCmdWasAngular) {
                // Just started a turn – we do NOT update heading setpoint here
                lastCmdWasAngular = true;
            }
            motionController.setTargetVelocity(0.0f, cmd.angular);
        } else {
            // Straight or stop
            if (lastCmdWasAngular) {
                // Just finished a turn – update heading setpoint to new yaw
                motionController.setHeadingSetpoint(yawRad, true);
                lastCmdWasAngular = false;
            }
            motionController.setStraight(cmd.linear);
        }

        // Update motion controller (encoderless version)
        float motorsVolt[2] = {0.0f, 0.0f};
        motionController.update(leftTicksAvg, rightTicksAvg, yawRad, yawRateFiltered_rad, dt, motorsVolt);

        setLeftMotorsVoltage(motorsVolt[0]);
        setRightMotorsVoltage(motorsVolt[1]);

        bool leftMotorDir  = (motorsVolt[0] >= 0.0f);
        bool rightMotorDir = (motorsVolt[1] >= 0.0f);
        // Set encoder directions based on motor voltage polarity (for future use)
        encoderManager.setDirection(1, leftMotorDir);   // left motor encoder
        encoderManager.setDirection(2, rightMotorDir);  // right motor encoder
        // Optionally set unused encoders as well
        encoderManager.setDirection(0, leftMotorDir);
        encoderManager.setDirection(3, rightMotorDir);

        // Debug print once per second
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
// ---------- motionSensorTask ----------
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

// ---------- powerTask ----------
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

// ---------- ahrsTask ----------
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

// ---------- ahrsCalibrationTask ----------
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

// ---------- motorTask (speed test override) ----------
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

// ---------- speedTestTask (commented but defined) ----------
void speedTestTask(void *pvParameters) {
    // ... (keep as previous, unchanged)
}

// ---------- printTask ----------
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

// ---------- serialTask ----------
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


void manualControlsTask(void *parameters) {
    // ---- ADC & Pin Setup (safe to run inside task) ----
    analogReadResolution(12);               // 0-4095
    pinMode(JOYSTICK_X, INPUT_ANALOG);      // analog input
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);          // digital input (active low)

    const int deadzone = 15;                // ±15 in 0-255 range to prevent drift

    int xRaw = 0, yRaw = 0;
    uint8_t switchState = 0;

    for (;;) {
        // ---- Read and average 5 samples for stability ----
        xRaw = 0;
        yRaw = 0;
        for (int i = 0; i < 5; i++) {
            xRaw += analogRead(JOYSTICK_X);
            yRaw += analogRead(JOYSTICK_Y);
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        xRaw /= 5;
        yRaw /= 5;

        // ---- Map to 0-255 ----
        int x = map(xRaw, 0, 4095, 0, 255);
        int y = map(yRaw, 0, 4095, 0, 255);

        // ---- Apply deadzone (avoid joystick drift) ----
        if (abs(x - 127) < deadzone) x = 127;   // center
        if (abs(y - 127) < deadzone) y = 127;

        switchState = digitalRead(SWITCH);       // 0 = pressed (active low)

        Serial.printf("Joystick X: %d, Y: %d, Switch: %d\n", x, y, switchState);

        // ---- State detection (based on your original thresholds) ----
        bool shifted_f = (y < 95)  && (x > 95) && (x < 159);   // 127±32
        bool shifted_b = (y > 159) && (x > 95) && (x < 159);
        bool shifted_l = (x < 95)  && (y > 95) && (y < 159);
        bool shifted_r = (x > 159) && (y > 95) && (y < 159);
        bool shifted = shifted_f || shifted_b || shifted_l || shifted_r;



        // ---- 50 Hz update rate (20 ms) ----
        vTaskDelay(pdMS_TO_TICKS(20));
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
    xTaskCreate(manualControlsTask, "manualControl", 2048, NULL, 3, NULL);


    // Start the square path task (priority 2)
    xTaskCreate(squarePathTask, "SquarePath", 2048, NULL, 2, NULL);

    // Optional tasks (commented out)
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
    pinMode(JOYSTICK_X, INPUT_ANALOG);
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);

    pinMode(front_left_haptic, OUTPUT);
    pinMode(front_right_haptic, OUTPUT);
    pinMode(back_haptic, OUTPUT);

    analogWrite(front_left_haptic, 30);
    analogWrite(front_right_haptic, 30);
    analogWrite(back_haptic, 30);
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
    encoderManager.printAllTicks();
    setLeftMotorsVoltage(0);
    setRightMotorsVoltage(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // ---- Second half: counter‑clockwise ----
    Serial.println("Cal: Spinning counter‑clockwise...");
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
    encoderManager.printAllTicks();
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