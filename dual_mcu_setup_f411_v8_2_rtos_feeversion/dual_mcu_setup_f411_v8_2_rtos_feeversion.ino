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
#include "PCF8574.h"
#include <Adafruit_VL53L0X.h>

extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    Serial.print("STACK OVERFLOW in ");
    Serial.println(pcTaskName);
    while (1);
}

// ==================== SYSTEM STATE ====================
enum SystemState {
    STATE_INIT,
    STATE_CALIBRATING,
    STATE_IDLE,
    STATE_AUTONOMOUS,
    STATE_MANUAL
};
volatile SystemState systemState = STATE_INIT;
TaskHandle_t squarePathTaskHandle = NULL;
bool tofAvailable = false;

// ==================== TOF OBSTACLE DATA ====================
struct ObstacleData {
    float frontLeft_forward;   // mm
    float frontRight_forward;
    float backLeft_forward;
    float backRight_forward;
    float frontLeft_lateral;
    float frontRight_lateral;
    float backLeft_lateral;
    float backRight_lateral;
    float frontLeft_height;
    float frontRight_height;
    float backLeft_height;
    float backRight_height;
    bool frontLeft_obstacle;
    bool frontRight_obstacle;
    bool backLeft_obstacle;
    bool backRight_obstacle;
    uint32_t timestamp_ms;
};
ObstacleData obstacleData;
SemaphoreHandle_t obstacleMutex;

// ==================== POSE ESTIMATOR DATA ====================
struct Pose {
    float x; float y; float theta; uint32_t timestamp_ms;
};
Pose currentPose;
SemaphoreHandle_t poseMutex;

// ==================== PLANNER COMMAND ====================
struct PlannerCommand {
    float linear; float angular; float heading_deg; bool valid; uint32_t timestamp_ms;
};
PlannerCommand plannerCmd;
SemaphoreHandle_t plannerMutex;

// ==================== MANUAL COMMAND ====================
struct ManualCommand {
    float linear = 0.0f;
    float angular = 0.0f;
    bool active = false;
    bool turnPending = false;
    float targetHeading = 0.0f;
    float turnSpeed = 0.6f;   // rad/s
};
ManualCommand manualCmd;
SemaphoreHandle_t manualMutex;

// ==================== FINAL COMMAND (from watchdog) ====================
struct FinalCommand {
    float linear;
    float angular;
    uint8_t mode;   // 0=NORMAL, 1=AVOIDING, 2=HALTED
    uint32_t timestamp_ms;
};
FinalCommand finalCmd;
SemaphoreHandle_t finalMutex;

// ==================== CONTROL MODE ====================
enum ControlMode { MODE_AUTONOMOUS = 0, MODE_MANUAL = 1 };
volatile ControlMode currentMode = MODE_MANUAL;   // <--- START IN MANUAL
volatile bool modeSwitchPending = false;

// ==================== SPEED TEST LOG ====================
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

// Joystick active thresholds (as provided)
#define stick_b_active_val (127 - 22)   // 105
#define stick_f_active_val (127 + 22)   // 149
#define stick_r_active_val (127 + 22)   // 149
#define stick_l_active_val (127 - 22)   // 105

// Helper: map float value from one range to another
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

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
void squarePathTask(void *pvParameters);
void tofSensorTask(void *pvParameters);
void obstacleWatchdogTask(void *pvParameters);
void manualControlsTask(void *pvParameters);

// ==================== TASKS ====================

// ---------- Square Path (2m × 2m) with Pose Feedback & turnToHeading ----------
void squarePathTask(void *pvParameters) {
    while (!isSystemReady()) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(3000));

    // ---- If we are NOT in autonomous mode, suspend immediately ----
    if (systemState != STATE_AUTONOMOUS || currentMode != MODE_AUTONOMOUS) {
        vTaskSuspend(NULL);
    }

    Serial.println("SquarePath: Starting square with pose feedback.");

    const float SPEED = 0.35f;
    const float SIDE_LENGTH = 2.0f;
    const float TURN_ANGLE_DEG = 90.0f;
    const float TURN_TOLERANCE_DEG = 2.0f;
    const float DIST_TOLERANCE_M = 0.05f;

    float currentHeading = 0;
    {
        motionSensorPacket_t localData;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        localData = ahrsData;
        xSemaphoreGive(ahrsMutex);
        currentHeading = localData.yaw;
    }
    float targetHeading = currentHeading;
    int side = 0;

    while (side < 4) {
        // ---- Check mode at the start of each segment ----
        if (systemState != STATE_AUTONOMOUS || currentMode != MODE_AUTONOMOUS) {
            vTaskSuspend(NULL);
        }

        // ---- Move straight ----
        float startX, startY;
        xSemaphoreTake(poseMutex, portMAX_DELAY);
        startX = currentPose.x;
        startY = currentPose.y;
        xSemaphoreGive(poseMutex);

        xSemaphoreTake(plannerMutex, portMAX_DELAY);
        plannerCmd.linear = SPEED;
        plannerCmd.angular = 0;
        plannerCmd.heading_deg = currentHeading;
        plannerCmd.valid = true;
        plannerCmd.timestamp_ms = millis();
        xSemaphoreGive(plannerMutex);

        bool distReached = false;
        while (!distReached) {
            if (systemState != STATE_AUTONOMOUS || currentMode != MODE_AUTONOMOUS) {
                vTaskSuspend(NULL);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            float x, y;
            xSemaphoreTake(poseMutex, portMAX_DELAY);
            x = currentPose.x;
            y = currentPose.y;
            xSemaphoreGive(poseMutex);
            float dx = x - startX;
            float dy = y - startY;
            float dist = sqrt(dx*dx + dy*dy);
            if (dist >= SIDE_LENGTH - DIST_TOLERANCE_M) {
                distReached = true;
            }
        }

        // Stop
        xSemaphoreTake(plannerMutex, portMAX_DELAY);
        plannerCmd.linear = 0;
        plannerCmd.angular = 0;
        plannerCmd.heading_deg = currentHeading;
        plannerCmd.valid = true;
        plannerCmd.timestamp_ms = millis();
        xSemaphoreGive(plannerMutex);
        vTaskDelay(pdMS_TO_TICKS(500));

        // ---- Turn if not last side ----
        if (side < 3) {
            targetHeading += TURN_ANGLE_DEG;
            if (targetHeading >= 360.0f) targetHeading -= 360.0f;

            motionController.turnToHeading(targetHeading, 0.8f);
            while (motionController.isTurnActive()) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }

            motionController.setTargetVelocity(0, 0);
            vTaskDelay(pdMS_TO_TICKS(500));

            currentHeading = targetHeading;
            Serial.printf("SquarePath: side %d, heading %.2f°\n", side+1, currentHeading);
        }
        side++;
    }

    // Hold
    xSemaphoreTake(plannerMutex, portMAX_DELAY);
    plannerCmd.linear = 0;
    plannerCmd.angular = 0;
    plannerCmd.heading_deg = currentHeading;
    plannerCmd.valid = true;
    plannerCmd.timestamp_ms = millis();
    xSemaphoreGive(plannerMutex);
    Serial.println("SquarePath: complete.");
    vTaskSuspend(NULL);
}

// ---------- TOF Sensor Task (10 Hz) – Graceful failure handling ----------
void tofSensorTask(void *pvParameters) {
    while (!isSystemReady()) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    const TickType_t period = pdMS_TO_TICKS(100);
    TickType_t lastWake = xTaskGetTickCount();

    PCF8574 pcf8574(0x27);
    int xshutPins[4] = {7, 6, 3, 2};
    uint8_t sensorAddresses[4] = {0x30, 0x31, 0x32, 0x33};
    Adafruit_VL53L0X lox[4];
    bool sensorReady[4] = {false, false, false, false};

    int sensorToLogical[4] = {1, 3, 2, 0};

    static float lastReadings[4][3] = {{0,0,0},{0,0,0},{0,0,0},{0,0,0}};
    static int readIndex[4] = {0,0,0,0};

    if (!pcf8574.begin()) {
        Serial.println("TOF: PCF8574 init failed! TOF unavailable.");
        tofAvailable = false;
        vTaskDelete(NULL);
        return;
    }

    for (int i=0; i<4; i++) pcf8574.write(xshutPins[i], LOW);
    vTaskDelay(pdMS_TO_TICKS(100));
    for (int i=0; i<4; i++) {
        pcf8574.write(xshutPins[i], HIGH);
        vTaskDelay(pdMS_TO_TICKS(50));
        if (lox[i].begin(sensorAddresses[i])) {
            sensorReady[i] = true;
            lox[i].configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_ACCURACY);
        } else {
            sensorReady[i] = false;
            Serial.printf("TOF: Sensor %d init failed\n", i);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    bool anyReady = false;
    for (int i=0; i<4; i++) if (sensorReady[i]) anyReady = true;
    if (!anyReady) {
        Serial.println("TOF: No sensors ready! TOF unavailable.");
        tofAvailable = false;
        vTaskDelete(NULL);
        return;
    }
    tofAvailable = true;
    Serial.println("TOF: Sensors ready (raw mode).");

    for (;;) {
        float logicalDist[4] = {0,0,0,0};

        for (int phys = 0; phys < 4; phys++) {
            if (!sensorReady[phys]) continue;

            VL53L0X_RangingMeasurementData_t measure;
            lox[phys].rangingTest(&measure, false);
            int rawDist = measure.RangeMilliMeter;
            uint8_t status = measure.RangeStatus;

            bool valid = (status == 0 || status == 3) && rawDist > 10;
            float filteredDist = 0.0f;

            if (valid) {
                lastReadings[phys][readIndex[phys] % 3] = rawDist;
                readIndex[phys]++;
                if (readIndex[phys] >= 3) {
                    float a = lastReadings[phys][0];
                    float b = lastReadings[phys][1];
                    float c = lastReadings[phys][2];
                    if (a > b) { float t = a; a = b; b = t; }
                    if (b > c) { float t = b; b = c; c = t; }
                    if (a > b) { float t = a; a = b; b = t; }
                    filteredDist = b;
                } else {
                    filteredDist = rawDist;
                }
            } else {
                filteredDist = 0.0f;
            }

            int logical = sensorToLogical[phys];
            logicalDist[logical] = filteredDist;
        }

        xSemaphoreTake(obstacleMutex, portMAX_DELAY);
        obstacleData.frontLeft_forward = logicalDist[0];
        obstacleData.frontRight_forward = logicalDist[1];
        obstacleData.backLeft_forward = logicalDist[2];
        obstacleData.backRight_forward = logicalDist[3];
        obstacleData.timestamp_ms = millis();
        xSemaphoreGive(obstacleMutex);

        static uint32_t lastPrint = 0;
        if (millis() - lastPrint > 1000) {
            lastPrint = millis();
            Serial.printf("TOF (raw): FL=%.0f FR=%.0f SL=%.0f SR=%.0f mm\n",
                          logicalDist[0], logicalDist[1], logicalDist[2], logicalDist[3]);
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------- Manual Controls Task (Proportional Linear + Angular) ----------
void manualControlsTask(void *parameters) {
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(JOYSTICK_X, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);

    analogReadResolution(8);          // 0-255 range

    const float MAX_LINEAR_SPEED = 0.5f;    // m/s
    const float MIN_LINEAR_SPEED = 0.1f;    // m/s
    const float MAX_ANGULAR_SPEED = 1.0f;   // rad/s

    const int CENTER = 127;
    const int DEADZONE = 32;                 // deadzone from center

    bool switchPressed = false;
    uint32_t switchPressStart = 0;
    bool modeRequested = false;

    for (;;) {
        // Read and average 5 samples
        int xRaw = 0, yRaw = 0;
        for (int i = 0; i < 5; i++) {
            xRaw += analogRead(JOYSTICK_X);
            yRaw += analogRead(JOYSTICK_Y);
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        xRaw /= 5;
        yRaw /= 5;

        // Print raw values every 200 ms (even if system not ready)
        static uint32_t lastRawPrint = 0;
        if (millis() - lastRawPrint > 200) {
            lastRawPrint = millis();
            Serial.printf("Raw Joystick: X=%d Y=%d\n", xRaw, yRaw);
        }

        if (!isSystemReady()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Apply deadzone
        int x = (abs(xRaw - CENTER) < DEADZONE) ? CENTER : xRaw;
        int y = (abs(yRaw - CENTER) < DEADZONE) ? CENTER : yRaw;

        // Linear velocity from Y axis
        float linear = 0.0f;
        if (y < CENTER - DEADZONE) {          // forward
            linear = mapFloat(y, CENTER - DEADZONE, 0, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED);
        } else if (y > CENTER + DEADZONE) {   // backward
            linear = mapFloat(y, CENTER + DEADZONE, 255, -MIN_LINEAR_SPEED, -MAX_LINEAR_SPEED);
        }

        // Angular velocity from X axis
        float angular = 0.0f;
        if (x < CENTER - DEADZONE) {          // left
            angular = mapFloat(x, CENTER - DEADZONE, 0, 0.0f, MAX_ANGULAR_SPEED);
        } else if (x > CENTER + DEADZONE) {   // right
            angular = mapFloat(x, CENTER + DEADZONE, 255, 0.0f, -MAX_ANGULAR_SPEED);
        }

        // Store into manualCmd
        xSemaphoreTake(manualMutex, portMAX_DELAY);
        manualCmd.linear = linear;
        manualCmd.angular = angular;
        manualCmd.active = (linear != 0.0f) || (angular != 0.0f);
        manualCmd.turnPending = false;
        xSemaphoreGive(manualMutex);

        // Mode switching logic
        bool switchActive = (digitalRead(SWITCH) == LOW);
        if (switchActive && !switchPressed) {
            switchPressed = true;
            switchPressStart = millis();
        } else if (!switchActive && switchPressed) {
            switchPressed = false;
        }
        if (switchPressed && (millis() - switchPressStart >= 3000) && !modeRequested) {
            modeRequested = true;
            modeSwitchPending = true;
            Serial.println("ManualControl: Mode switch requested.");
            switchPressed = false;
        }

        // Debug print for mapped values
        static uint32_t lastPrint = 0;
        if (millis() - lastPrint > 200) {
            lastPrint = millis();
            Serial.printf("Manual: X=%d Y=%d | lin=%.2f ang=%.2f | active=%d\n",
                          x, y, linear, angular, manualCmd.active);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ---------- Obstacle Watchdog (checks tofAvailable) ----------
void obstacleWatchdogTask(void *pvParameters) {
    const TickType_t period = pdMS_TO_TICKS(50);
    TickType_t lastWake = xTaskGetTickCount();

    const float STOP_DIST = 0.30f;
    const float SAFE_DIST = 0.60f;
    const float SIDE_SAFE = 0.40f;
    const float TURN_GAIN = 0.6f;

    for (;;) {
        if (!isSystemReady()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (!tofAvailable) {
            PlannerCommand planner;
            xSemaphoreTake(plannerMutex, portMAX_DELAY);
            planner = plannerCmd;
            xSemaphoreGive(plannerMutex);

            xSemaphoreTake(finalMutex, portMAX_DELAY);
            finalCmd.linear = planner.linear;
            finalCmd.angular = planner.angular;
            finalCmd.mode = 0;
            finalCmd.timestamp_ms = millis();
            xSemaphoreGive(finalMutex);
            vTaskDelayUntil(&lastWake, period);
            continue;
        }

        ObstacleData obs;
        xSemaphoreTake(obstacleMutex, portMAX_DELAY);
        obs = obstacleData;
        xSemaphoreGive(obstacleMutex);

        float fl = (obs.frontLeft_forward > 10) ? obs.frontLeft_forward / 1000.0f : 10.0f;
        float fr = (obs.frontRight_forward > 10) ? obs.frontRight_forward / 1000.0f : 10.0f;
        float bl = (obs.backLeft_forward > 10) ? obs.backLeft_forward / 1000.0f : 10.0f;
        float br = (obs.backRight_forward > 10) ? obs.backRight_forward / 1000.0f : 10.0f;

        PlannerCommand planner;
        xSemaphoreTake(plannerMutex, portMAX_DELAY);
        planner = plannerCmd;
        xSemaphoreGive(plannerMutex);

        float finalLinear = planner.linear;
        float finalAngular = 0.0f;
        uint8_t mode = 0;

        if ((fl < STOP_DIST && fl > 0.01f) || (fr < STOP_DIST && fr > 0.01f)) {
            mode = 2;
            finalLinear = 0.0f;
            finalAngular = 0.0f;
        } else if (fl < SAFE_DIST && fl > 0.01f) {
            mode = 1;
            finalLinear = planner.linear * 0.4f;
            finalAngular = -TURN_GAIN;
        } else if (fr < SAFE_DIST && fr > 0.01f) {
            mode = 1;
            finalLinear = planner.linear * 0.4f;
            finalAngular = TURN_GAIN;
        } else if (bl < SIDE_SAFE && bl > 0.01f) {
            mode = 1;
            finalLinear = planner.linear * 0.6f;
            finalAngular = TURN_GAIN;
        } else if (br < SIDE_SAFE && br > 0.01f) {
            mode = 1;
            finalLinear = planner.linear * 0.6f;
            finalAngular = -TURN_GAIN;
        } else {
            mode = 0;
            finalLinear = planner.linear;
            finalAngular = 0.0f;
        }

        if (planner.linear == 0.0f && planner.angular == 0.0f) {
            mode = 0;
            finalLinear = 0.0f;
            finalAngular = 0.0f;
        }

        xSemaphoreTake(finalMutex, portMAX_DELAY);
        finalCmd.linear = finalLinear;
        finalCmd.angular = finalAngular;
        finalCmd.mode = mode;
        finalCmd.timestamp_ms = millis();
        xSemaphoreGive(finalMutex);

        vTaskDelayUntil(&lastWake, period);
    }
}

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

        // Correct encoder indices: left = 0, right = 2
        float leftTicksAvg  = (float)localData.encoder_ticks[0];
        float rightTicksAvg = (float)localData.encoder_ticks[2];
        float yawRad = localData.yaw * DEG_TO_RAD;
        float yawRateFiltered_rad = localData.yawRateFiltered * DEG_TO_RAD;

        if (fabsf(yawRateFiltered_rad) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        } else if (fabsf(yawRateFiltered_rad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        }
        last_yawRate = yawRateFiltered_rad;

        if (modeSwitchPending) {
            modeSwitchPending = false;
            if (currentMode == MODE_AUTONOMOUS) {
                currentMode = MODE_MANUAL;
                systemState = STATE_MANUAL;
                Serial.println("Switched to MANUAL mode.");
                if (squarePathTaskHandle != NULL) {
                    vTaskSuspend(squarePathTaskHandle);
                }
            } else {
                currentMode = MODE_AUTONOMOUS;
                systemState = STATE_AUTONOMOUS;
                Serial.println("Switched to AUTONOMOUS mode.");
                if (squarePathTaskHandle != NULL) {
                    vTaskResume(squarePathTaskHandle);
                }
            }
        }

        if (currentMode == MODE_MANUAL) {
            ManualCommand cmd;
            xSemaphoreTake(manualMutex, portMAX_DELAY);
            cmd = manualCmd;
            xSemaphoreGive(manualMutex);

            if (cmd.active) {
                if (fabs(cmd.angular) > 0.01f) {
                    // Use both linear and angular (or pure rotation)
                    motionController.setTargetVelocity(cmd.linear, cmd.angular);
                } else {
                    // Straight drive with heading lock
                    float currentYaw = localData.yaw;
                    motionController.setHeadingSetpoint(currentYaw * DEG_TO_RAD, true);
                    motionController.setStraight(cmd.linear);
                }
            } else {
                // Idle: hold heading and stop
                float currentYaw = localData.yaw;
                motionController.setHeadingSetpoint(currentYaw * DEG_TO_RAD, true);
                motionController.setStraight(0);
            }
        } else {
            if (motionController.isTurnActive()) {
                // let it finish
            } else {
                FinalCommand cmd;
                xSemaphoreTake(finalMutex, portMAX_DELAY);
                cmd = finalCmd;
                xSemaphoreGive(finalMutex);

                if (cmd.mode == 2) {
                    motionController.setTargetVelocity(0, 0);
                } else if (cmd.mode == 1 || fabs(cmd.angular) > 0.001f) {
                    motionController.setTargetVelocity(cmd.linear, cmd.angular);
                } else {
                    PlannerCommand planner;
                    xSemaphoreTake(plannerMutex, portMAX_DELAY);
                    planner = plannerCmd;
                    xSemaphoreGive(plannerMutex);
                    motionController.setHeadingSetpoint(planner.heading_deg * DEG_TO_RAD, true);
                    motionController.setStraight(cmd.linear);
                }
            }
        }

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
            Serial.printf("MCtrl: dt=%.3f L=%.1f R=%.1f yaw=%.2f yawRate=%.2f V_L=%.2f V_R=%.2f mode=%d\n",
                          dt, leftTicksAvg, rightTicksAvg, localData.yaw, localData.yawRateFiltered,
                          motorsVolt[0], motorsVolt[1], currentMode);
            Serial.flush();
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------- Pose Estimator (for odometry) ----------
void poseEstimatorTask(void *pvParameters) {
    const TickType_t period = pdMS_TO_TICKS(20);
    TickType_t lastWake = xTaskGetTickCount();

    const float TICKS_PER_METER_VAL = TICKS_PER_METER;
    int32_t prevLeftTicks = 0, prevRightTicks = 0;
    bool first = true;

    for (;;) {
        if (!isSystemReady()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        int32_t leftTicks, rightTicks;
        float yawRad;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        leftTicks = ahrsData.encoder_ticks[0];   // left
        rightTicks = ahrsData.encoder_ticks[2];  // right
        yawRad = ahrsData.yaw * DEG_TO_RAD;
        xSemaphoreGive(ahrsMutex);

        if (first) {
            prevLeftTicks = leftTicks;
            prevRightTicks = rightTicks;
            xSemaphoreTake(poseMutex, portMAX_DELAY);
            currentPose.x = 0;
            currentPose.y = 0;
            currentPose.theta = yawRad;
            currentPose.timestamp_ms = millis();
            xSemaphoreGive(poseMutex);
            first = false;
            vTaskDelayUntil(&lastWake, period);
            continue;
        }

        int32_t dLeft = leftTicks - prevLeftTicks;
        int32_t dRight = rightTicks - prevRightTicks;

        float leftDist = dLeft / TICKS_PER_METER_VAL;
        float rightDist = dRight / TICKS_PER_METER_VAL;
        float center = (leftDist + rightDist) / 2.0f;

        float newTheta = yawRad;
        float avgTheta = currentPose.theta + 0.5f * (newTheta - currentPose.theta);
        float dx = center * cos(avgTheta);
        float dy = center * sin(avgTheta);

        xSemaphoreTake(poseMutex, portMAX_DELAY);
        currentPose.x += dx;
        currentPose.y += dy;
        currentPose.theta = newTheta;
        currentPose.timestamp_ms = millis();
        xSemaphoreGive(poseMutex);

        prevLeftTicks = leftTicks;
        prevRightTicks = rightTicks;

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

        // Populate left (0) and right (2) encoder ticks
        localData.encoder_ticks[0] = encoderManager.getTicks(0);
        localData.encoder_ticks[2] = encoderManager.getTicks(2);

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
        analogReadResolution(12);  // ensure 12-bit for battery
        uint32_t adcSum = 0;
        for(uint8_t i = 0; i < 5; i++) adcSum += analogRead(BATTERY_PIN);
        float avgAdc = (float)adcSum / 5;
        BATTERY_VOLTAGE = (avgAdc / 930) * BATTERY_FULL_VOLT;

        static uint32_t lastPrint = 0;
        if (millis() - lastPrint > 1000) {
            lastPrint = millis();
            Serial.printf("Battery: %.2f V\n", BATTERY_VOLTAGE);
        }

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

    while (BATTERY_VOLTAGE < 9.0f) {
        vTaskDelay(pdMS_TO_TICKS(100));
        Serial.printf("Waiting for battery > 9V, current: %.2f V\n", BATTERY_VOLTAGE);
    }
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
    systemState = STATE_IDLE;
    currentMode = MODE_MANUAL;
    Serial.println("Calibration complete. System IDLE, mode MANUAL.");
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

// ---------- FULL SPEED TEST TASK (correct encoders) ----------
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
                int32_t initRight = encoderManager.getTicks(2);
                float yaw_start;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_start = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                TickType_t xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeft = encoderManager.getTicks(0);
                int32_t finalRight = encoderManager.getTicks(2);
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
                int32_t initRightB = encoderManager.getTicks(2);
                float yaw_startB;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_startB = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeftB = encoderManager.getTicks(0);
                int32_t finalRightB = encoderManager.getTicks(2);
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

                // ---- Left turn ----
                speedTestLeftVoltage = -voltage;
                speedTestRightVoltage = voltage;
                Serial.printf("TURN_LEFT,%.2f\n", voltage);

                int32_t initLeft = encoderManager.getTicks(0);
                int32_t initRight = encoderManager.getTicks(2);
                float yaw_start;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_start = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                TickType_t xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeft = encoderManager.getTicks(0);
                int32_t finalRight = encoderManager.getTicks(2);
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

                // ---- Right turn ----
                speedTestLeftVoltage = voltage;
                speedTestRightVoltage = -voltage;
                Serial.printf("TURN_RIGHT,%.2f\n", voltage);

                int32_t initLeftR = encoderManager.getTicks(0);
                int32_t initRightR = encoderManager.getTicks(2);
                float yaw_startR;
                xSemaphoreTake(ahrsMutex, portMAX_DELAY);
                yaw_startR = ahrsData.yaw;
                xSemaphoreGive(ahrsMutex);

                xLastWakeTime = xTaskGetTickCount();
                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(runTimeMs));

                int32_t finalLeftR = encoderManager.getTicks(0);
                int32_t finalRightR = encoderManager.getTicks(2);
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
    Serial.println("Speed test logs reset.");
}

void appendSpeedTestLog(const speed_test_log_t &log) {
    if (logBufferCount < MAX_SPEED_TEST_LOGS) {
        logBuffer[logBufferCount++] = log;
    } else {
        Serial.println("Log buffer overflow!");
    }
}

void printBufferLogs() {
    Serial.println("==== RAM Buffer Logs ====");
    if (logBufferCount == 0) { Serial.println("No logs."); return; }
    const char* typeStr[] = {"BACK","FWD","L_TURN","R_TURN"};
    for (uint8_t i=0; i<logBufferCount; i++) {
        speed_test_log_t &log = logBuffer[i];
        uint8_t type = log.isForward & 0x03;
        Serial.printf("Log %d: %s L_V=%.2f R_V=%.2f L_S=%.2f R_S=%.2f YR=%.2f\n",
                      i, typeStr[type], log.leftVoltage, log.rightVoltage,
                      log.leftSpeed, log.rightSpeed, log.yawRate);
    }
    Serial.println("===========================");
}

void dumpSpeedTestLogs() { printBufferLogs(); }

// ==================== SETUP ====================
void setup() {
    Serial.begin(115200);
    delay(2000);

    ahrsMutex = xSemaphoreCreateMutex();
    sysPwrMutex = xSemaphoreCreateMutex();
    speedTestSemaphore = xSemaphoreCreateBinary();
    sysEventGroup = xEventGroupCreate();
    poseMutex = xSemaphoreCreateMutex();
    plannerMutex = xSemaphoreCreateMutex();
    finalMutex = xSemaphoreCreateMutex();
    obstacleMutex = xSemaphoreCreateMutex();
    manualMutex = xSemaphoreCreateMutex();

    if (!ahrsMutex || !sysPwrMutex || !speedTestSemaphore || !sysEventGroup ||
        !poseMutex || !plannerMutex || !finalMutex || !obstacleMutex || !manualMutex) {
        Serial.println("Mutex creation failed!");
        while (1);
    }

    if (initAllHardware(&hardwareSensorStatus)) {
        hardwareInitialized = true;
        xEventGroupSetBits(sysEventGroup, EVT_RUNNING);
    } else {
        while (1);
    }

    xTaskCreate(ahrsTask, "AHRS", 1024, NULL, 5, &ahrsHandle);
    xTaskCreate(motionSensorTask, "MotionSensor", 1024, NULL, 4, &motionSensorHandle);
    xTaskCreate(powerTask, "Power", 1024, NULL, 1, &powerHandle);
    xTaskCreate(motionControllerTask, "MotionCtrl", 2048, NULL, 3, NULL);
    xTaskCreate(ahrsCalibrationTask, "Calibration", 2048, NULL, 5, NULL);
    // xTaskCreate(serialTask, "Serial", 1024, NULL, 0, NULL);
    xTaskCreate(printTask, "Print", 2048, NULL, 0, &printHandle);
    xTaskCreate(poseEstimatorTask, "PoseEst", 1024, NULL, 2, NULL);
    xTaskCreate(tofSensorTask, "TOF", 4096, NULL, 4, NULL);
    xTaskCreate(obstacleWatchdogTask, "Watchdog", 2048, NULL, 4, NULL);
    xTaskCreate(manualControlsTask, "Manual", 2048, NULL, 3, NULL);
    xTaskCreate(squarePathTask, "SquarePath", 2048, NULL, 1, &squarePathTaskHandle);

    // Optional tasks (commented out)
    // xTaskCreate(motorTask, "Motor", 1024, NULL, 3, &motorHandle);
    // xTaskCreate(speedTestTask, "SpeedTest", 4096, NULL, 2, NULL);

    Serial.println("All tasks created.");
    vTaskStartScheduler();
}

void loop() {}

// ==================== HARDWARE INIT ====================
bool initAllHardware(uint8_t* errorCode) {
    pinMode(LED_BUILTIN, OUTPUT);
    if(!ahrs.begin()) {
        Serial.println("AHRS init failed!");
        *errorCode = 1; return false;
    }
    Serial.println("IMU initialized.");

    if(!initMotorDrivers()) {
        Serial.println("Motor driver init failed");
        *errorCode = 2; return false;
    }
    STMPWMTimer::debug();
    encoderManager.setDebounceBits(6);
    if(!encoderManager.addEncoder(ENCODER_PIN_1) ||
       !encoderManager.addEncoder(ENCODER_PIN_2) ||
       !encoderManager.addEncoder(ENCODER_PIN_3) ||
       !encoderManager.addEncoder(ENCODER_PIN_4)) {
        *errorCode = 3; return false;
    }
    encoderManager.setDebounceBits(6);
    if(!encoderManager.begin(5000, TIM2)) {
        *errorCode = 3; return false;
    }
    encoderManager.printDebugInfo();
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(JOYSTICK_X, INPUT_ANALOG);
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
    Serial.println("2D Mag Cal: Spin robot 360°...");
    ahrs.mag.startCalibration();
    const int stepDelayMs = 200;
    int steps = (duration/2) / stepDelayMs;
    if (steps < 1) steps = 1;
    float voltage = 6.3;

    for (int i=0; i<steps; i++) {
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

    for (int i=0; i<steps; i++) {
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