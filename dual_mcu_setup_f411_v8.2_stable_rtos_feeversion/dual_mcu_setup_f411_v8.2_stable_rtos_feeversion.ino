// =====================================================================
//  dual_mcu_setup_f411_v8.2_stable_rtos_feeversion.ino
//
//  I2C bus sharing model (mutex-enforced timeslice):
//    - tofTask runs a single-shot blocking burst every 1000 ms.
//    - During the burst it holds i2cMutex AND raises tofBurstActive.
//    - Wire.setTimeout(20) caps per-transaction I2C stalls so a stuck
//      sensor can't freeze the whole system for 40+ seconds.
//
//  NOTE: delay() on STM32duino_FreeRTOS is a CPU busy-wait. It does
//  not yield. The Adafruit/ST library calls delay(1) inside its polling
//  loop; when a sensor is unresponsive this busy-waits the CPU. The
//  Wire timeout cap is the only mitigation available without editing
//  the Adafruit library's platform file.
//
//  Priorities: calibration(8) > tof(7) > ahrs(6) > motionSensor(5)
//              > motionCtrl(3) = manual(3) > power(2)
// =====================================================================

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

// ==================== SHARED STATE ====================
struct Pose          { float x, y, theta; uint32_t timestamp_ms; };
struct PlannerCommand{ float linear, angular, heading_deg; bool valid; uint32_t timestamp_ms; };
struct FinalCommand  { float linear, angular; uint8_t mode; uint32_t timestamp_ms; };
struct ManualCommand { float linear = 0.0f; float angular = 0.0f; bool active = false; };
struct ObstacleData  { float frontLeft, frontRight, backLeft, backRight; uint32_t timestamp_ms; };

Pose           currentPose;    SemaphoreHandle_t poseMutex;
PlannerCommand plannerCmd;     SemaphoreHandle_t plannerMutex;
FinalCommand   finalCmd;       SemaphoreHandle_t finalMutex;
ManualCommand  manualCmd;      SemaphoreHandle_t manualMutex;
ObstacleData   obstacleData;   SemaphoreHandle_t obstacleMutex;

// ==================== SPEED-TEST LOG ====================
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    float leftVoltage, rightVoltage, leftSpeed, rightSpeed, yawRate;
    uint8_t isForward;
} speed_test_log_t;
#define MAX_SPEED_TEST_LOGS 64
speed_test_log_t logBuffer[MAX_SPEED_TEST_LOGS];
uint8_t logBufferCount = 0;

// ==================== SYSTEM EVENTS ====================
#define EVT_RUNNING       (1 << 0)
#define EVT_CALIB_REQUEST (1 << 1)
#define EVT_CALIBRATED    (1 << 2)
EventGroupHandle_t sysEventGroup;

bool isSystemReady() {
    EventBits_t bits = xEventGroupGetBits(sysEventGroup);
    return (bits & EVT_RUNNING) && (bits & EVT_CALIBRATED) && !(bits & EVT_CALIB_REQUEST);
}

// ==================== TOF HARDWARE ====================
PCF8574 pcf8574(0x27);
int     xshutPins[4]      = {7, 6, 3, 2};
uint8_t sensorAddresses[4]= {0x30, 0x31, 0x32, 0x33};
Adafruit_VL53L0X lox[4];
bool    sensorReady[4]    = {false, false, false, false};

volatile bool tofBurstActive = false;

// ==================== GLOBAL OBJECTS ====================
EncoderManager   encoderManager;
AHRS             ahrs(SDA_PIN, SCL_PIN, 400000UL);
MotionController motionController;

motionSensorPacket_t ahrsData;  SemaphoreHandle_t ahrsMutex;
SemaphoreHandle_t sysPwrMutex;
SemaphoreHandle_t speedTestSemaphore;
SemaphoreHandle_t i2cMutex;

bool    hardwareInitialized  = false;
uint8_t hardwareSensorStatus = 0;

volatile bool speedTestMode    = false;
volatile bool speedTestRunning = false;
volatile bool speedTestDone    = false;

TaskHandle_t ahrsHandle = NULL, motionSensorHandle = NULL, printHandle = NULL,
             powerHandle = NULL, motionControllerHandle = NULL, tofHandle = NULL;

// ==================== PROTOTYPES ====================
bool initAllHardware(uint8_t* errorCode);
void calibrateMagnetometer2D(int duration);
void dumpSpeedTestLogs();
void resetSpeedTestLogs();
void printBufferLogs();

void ahrsTask(void*);
void tofTask(void*);
void ahrsCalibrationTask(void*);
void motionSensorTask(void*);
void motionControllerTask(void*);
void manualControlsTask(void*);
void powerTask(void*);
void serialTask(void*);
void printTask(void*);

float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ==================== AHRS TASK ====================
// 200 Hz nominal. During the ToF burst blocks on i2cMutex.
// vTaskDelay (not vTaskDelayUntil) so it never catch-up-bursts after
// a long stall — that behaviour was starving the ToF polling loop.
void ahrsTask(void *pvParameters) {
    const TickType_t period = pdMS_TO_TICKS(5);

    uint32_t updateCount  = 0;
    uint32_t lastPrint    = millis();
    const uint32_t PRINT_PERIOD_MS = 1000;

    for (;;) {
        if (!isSystemReady()) {
            lastPrint = millis();
            updateCount = 0;
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
            ahrs.update();
            updateCount++;
            xSemaphoreGive(i2cMutex);
        }

        uint32_t now = millis();
        if (now - lastPrint >= PRINT_PERIOD_MS) {
            Serial.printf("[AHRS-RATE] %lu updates in %lums -> %lu Hz | tasks=%u heap=%lu\n",
                          (unsigned long)updateCount,
                          (unsigned long)(now - lastPrint),
                          (unsigned long)updateCount,
                          (unsigned)uxTaskGetNumberOfTasks(),
                          (unsigned long)xPortGetFreeHeapSize());
            updateCount = 0;
            lastPrint   = now;
        }

        vTaskDelay(period);
    }
}

// ==================== TOF TASK ====================
void tofTask(void *pvParameters) {
    xEventGroupWaitBits(sysEventGroup, EVT_CALIBRATED, pdFALSE, pdTRUE, portMAX_DELAY);

    Serial.println("[TOF] Init: starting sensor bring-up");

    // Init uses delay() (busy-wait) rather than vTaskDelay(). We hold
    // i2cMutex throughout, so no other task can touch the bus anyway,
    // and the sequence only takes ~340 ms total.
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
        for (int i = 0; i < 4; i++) pcf8574.write(xshutPins[i], LOW);
        delay(100);

        for (int i = 0; i < 4; i++) {
            pcf8574.write(xshutPins[i], HIGH);
            delay(50);

            Serial.printf("[TOF] Init sensor %d -> 0x%02X ... ", i, sensorAddresses[i]);
            if (lox[i].begin(sensorAddresses[i])) {
                lox[i].configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
                sensorReady[i] = true;
                Serial.println("OK");
            } else {
                sensorReady[i] = false;
                Serial.println("FAILED");
            }
            delay(10);
        }
        xSemaphoreGive(i2cMutex);
    } else {
        Serial.println("[TOF] Could not acquire i2cMutex for init — aborting");
        vTaskDelete(NULL);
    }

    int readyCount = 0;
    for (int i = 0; i < 4; i++) if (sensorReady[i]) readyCount++;
    Serial.printf("[TOF] %d/4 sensors ready\n", readyCount);


    Wire.setClock(400000);
    Wire.setTimeout(20);
    
    const TickType_t period = pdMS_TO_TICKS(1000);
    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        uint32_t t_start = micros();

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
            tofBurstActive = true;

            ObstacleData local;
            local.frontLeft = local.frontRight = local.backLeft = local.backRight = 9999.0f;
            local.timestamp_ms = millis();

            uint16_t raw_mm[4] = {0, 0, 0, 0};
            uint8_t  raw_st[4] = {255, 255, 255, 255};

            for (int i = 0; i < 4; i++) {
                if (!sensorReady[i]) continue;

                VL53L0X_RangingMeasurementData_t measure;
                uint32_t t_sensor = micros();
                VL53L0X_Error err = lox[i].rangingTest(&measure, false);
                uint32_t dur_us   = micros() - t_sensor;

                if (err != VL53L0X_ERROR_NONE) {
                    // Diagnostic: how long did the failing call take?
                    // With Wire.setTimeout(20), expect ~4-5 million µs.
                    // Without it, ~40+ million µs.
                    Serial.printf("[TOF] sensor %d err=%d took %luus\n",
                                  i, (int)err, (unsigned long)dur_us);
                    raw_mm[i] = 0;
                    raw_st[i] = 255;
                    continue;
                }

                uint8_t  st = measure.RangeStatus;
                uint16_t mm = measure.RangeMilliMeter;

                raw_mm[i] = mm;
                raw_st[i] = st;

                if ((st == 0 || st == 1 || st == 2 || st == 3) &&
                    mm > 30 && mm < 8000) {
                    switch (i) {
                        case 0: local.frontLeft  = mm; break;
                        case 1: local.backLeft = mm; break;
                        case 2: local.frontRight   = mm; break;
                        case 3: local.backRight  = mm; break;
                    }
                }
            }

            xSemaphoreGive(i2cMutex);
            tofBurstActive = false;

            xSemaphoreTake(obstacleMutex, portMAX_DELAY);
            obstacleData = local;
            xSemaphoreGive(obstacleMutex);

            uint32_t burst_us = micros() - t_start;
            Serial.printf("[TOF-DIAG] burst=%luus | "
                          "FL:%u(s%u) FR:%u(s%u) BL:%u(s%u) BR:%u(s%u)\n",
                          burst_us,
                          raw_mm[0], raw_st[0],
                          raw_mm[2], raw_st[2],
                        raw_mm[1], raw_st[1],
                          raw_mm[3], raw_st[3]);
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ==================== MANUAL CONTROLS ====================
void manualControlsTask(void *parameters) {
    pinMode(JOYSTICK_X, INPUT_ANALOG);
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);
    analogReadResolution(10);

    const int DEADZONE = 30;                 // slightly wider to absorb remaining drift
    const float MAX_LIN = 0.5f, MIN_LIN = 0.1f, MAX_ANG = 0.5f;

    // -------- Auto-calibrate joystick center --------
    // Average a burst of samples at startup. Assumes joystick is
    // untouched for the first ~200 ms after calibration completes.
    const int CAL_SAMPLES = 30;
    long sumX = 0, sumY = 0;
    for (int i = 0; i < CAL_SAMPLES; i++) {
        sumX += analogRead(JOYSTICK_X);
        sumY += analogRead(JOYSTICK_Y);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    const int CENTER_X = (int)(sumX / CAL_SAMPLES);
    const int CENTER_Y = (int)(sumY / CAL_SAMPLES);

    Serial.printf("[MANUAL] Joystick center calibrated: X=%d Y=%d\n",
                  CENTER_X, CENTER_Y);

    uint32_t lastPrint = 0;
    const uint32_t PRINT_PERIOD_MS = 1500;

    for (;;) {
        // Average 5 samples for noise
        int xRaw = 0, yRaw = 0;
        for (int i = 0; i < 5; i++) {
            xRaw += analogRead(JOYSTICK_X);
            yRaw += analogRead(JOYSTICK_Y);
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        int x = xRaw / 5;
        int y = yRaw / 5;

        // Snap to calibrated center inside the deadzone
        if (abs(x - CENTER_X) < DEADZONE) x = CENTER_X;
        if (abs(y - CENTER_Y) < DEADZONE) y = CENTER_Y;

        int dx  = x - CENTER_X;
        int dy  = y - CENTER_Y;
        int adx = abs(dx);
        int ady = abs(dy);

        float linear = 0.0f, angular = 0.0f;

        if (adx >= DEADZONE || ady >= DEADZONE) {
            if (adx > ady) {
                // ---- Horizontal: angular command ----
                if (dx > 0) angular = mapFloat(x, CENTER_X + DEADZONE, 1023, 0.0f, -MAX_ANG);
                else        angular = mapFloat(x, CENTER_X - DEADZONE, 0,    0.0f, +MAX_ANG);
            } else {
                // ---- Vertical: linear command ----
                // Start at 0 m/s at the deadzone edge so there's no jump
                if (dy > 0) linear = mapFloat(y, CENTER_Y + DEADZONE, 1023, 0.0f,  MAX_LIN);
                else        linear = mapFloat(y, CENTER_Y - DEADZONE, 0,    0.0f, -MAX_LIN);
            }
        }

        xSemaphoreTake(manualMutex, portMAX_DELAY);
        manualCmd.linear  = linear;
        manualCmd.angular = angular;
        manualCmd.active  = (fabsf(linear) > 0.001f) || (fabsf(angular) > 0.001f);
        xSemaphoreGive(manualMutex);

        uint32_t now = millis();
        if (now - lastPrint >= PRINT_PERIOD_MS) {
            lastPrint = now;
            Serial.printf("[MANUAL] x=%4d y=%4d (adx=%3d ady=%3d) | lin=%+5.2f ang=%+5.2f | active=%d\n",
                          x, y, adx, ady, linear, angular, manualCmd.active ? 1 : 0);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ==================== MOTION CONTROLLER ====================
void motionControllerTask(void *pvParameters) {
    const uint8_t task_period = 50;
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(task_period);
    CONTROL_DT = task_period / 1000.0f;
    static uint32_t prevTimestamp_ms = 0;
    static float last_yawRate = 0.0f;
    const float HYST_IN  = DEG_TO_RAD * 0.5f;
    const float HYST_OUT = DEG_TO_RAD * 1.0f;
    static bool headingInitialized = false, lastCmdWasAngular = false;

    for (;;) {
        if (!isSystemReady()) { lastWake = xTaskGetTickCount(); vTaskDelay(pdMS_TO_TICKS(1)); continue; }

        if (tofBurstActive) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        motionSensorPacket_t localData;
        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        localData = ahrsData;
        xSemaphoreGive(ahrsMutex);

        float dt = CONTROL_DT;
        if (prevTimestamp_ms != 0) {
            uint32_t now = localData.timestamp_ms;
            uint32_t delta = (now >= prevTimestamp_ms)
                           ? (now - prevTimestamp_ms)
                           : (UINT32_MAX - prevTimestamp_ms + now + 1);
            float dtc = delta / 1000.0f;
            if (dtc > 0.0f && dtc < 0.5f) dt = dtc;
        }
        prevTimestamp_ms = localData.timestamp_ms;

        float yawRad = localData.yaw * DEG_TO_RAD;
        float yawRateRad = localData.yawRateFiltered * DEG_TO_RAD;
        if (fabsf(yawRateRad) < HYST_IN) yawRateRad = 0.0f;
        else if (fabsf(yawRateRad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) yawRateRad = 0.0f;
        last_yawRate = yawRateRad;

        if (!headingInitialized) {
            motionController.setHeadingSetpoint(yawRad, true);
            motionController.setStraight(0);
            headingInitialized = true;
            lastCmdWasAngular = false;
        }

        ManualCommand cmd;
        xSemaphoreTake(manualMutex, portMAX_DELAY);
        cmd = manualCmd;
        xSemaphoreGive(manualMutex);

        if (fabsf(cmd.angular) > 0.01f) {
            lastCmdWasAngular = true;
            motionController.setTargetVelocity(0.0f, cmd.angular);
        } else {
            if (lastCmdWasAngular) {
                motionController.setHeadingSetpoint(yawRad, true);
                lastCmdWasAngular = false;
            }
            motionController.setStraight(cmd.linear);
        }

        float motorsVolt[2] = {0.0f, 0.0f};
        motionController.update(0.0f, 0.0f, yawRad, yawRateRad, dt, motorsVolt);
            
        setLeftMotorsVoltage(motorsVolt[0]);
        setRightMotorsVoltage(motorsVolt[1]);

        vTaskDelayUntil(&lastWake, period);
    }
}

// ==================== MOTION SENSOR ====================
void motionSensorTask(void *pvParameters) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(5);
    for (;;) {
        if (!isSystemReady()) { lastWake = xTaskGetTickCount(); vTaskDelay(pdMS_TO_TICKS(1)); continue; }

        motionSensorPacket_t localData;
        localData.timestamp_ms = millis();
        localData.roll    = ahrs.getRoll();
        localData.pitch   = ahrs.getPitch();
        localData.yaw     = ahrs.getYaw();
        localData.yawRate = ahrs.getYawRate();

        static float filteredYawRate = 0.0f;
        static bool  first = true;
        const float  alpha = 0.15f;
        if (first) { filteredYawRate = localData.yawRate; first = false; }
        else       filteredYawRate = alpha * localData.yawRate + (1.0f - alpha) * filteredYawRate;
        localData.yawRateFiltered = filteredYawRate;

        localData.encoder_ticks[0] = localData.encoder_ticks[1] =
        localData.encoder_ticks[2] = localData.encoder_ticks[3] = 0;

        ahrs.getAccel(localData.accel_g);
        ahrs.getGyro(localData.gyro_dps);

        xSemaphoreTake(ahrsMutex, portMAX_DELAY);
        ahrsData = localData;
        xSemaphoreGive(ahrsMutex);

        vTaskDelayUntil(&lastWake, period);
    }
}

// ==================== POWER ====================
void powerTask(void *parameters) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);
    for (;;) {
        analogReadResolution(10);
        uint32_t adcSum = 0;
        for (uint8_t i = 0; i < 5; i++) adcSum += analogRead(BATTERY_PIN);
        BATTERY_VOLTAGE = ((float)adcSum / 5.0f / 930.0f) * BATTERY_FULL_VOLT;
        vTaskDelayUntil(&lastWake, period);
    }
}

// ==================== CALIBRATION ====================
void ahrsCalibrationTask(void *pvParameters) {
    xEventGroupWaitBits(sysEventGroup, EVT_RUNNING, pdFALSE, pdFALSE, portMAX_DELAY);
    Serial.println("[CAL] Started.");
    xEventGroupSetBits(sysEventGroup, EVT_CALIB_REQUEST);
    xEventGroupClearBits(sysEventGroup, EVT_CALIBRATED);

    while (BATTERY_VOLTAGE < 9.0f) {
        vTaskDelay(pdMS_TO_TICKS(100));
        Serial.printf("[CAL] Waiting for battery > 9V (%.2f V)\n", BATTERY_VOLTAGE);
    }

    Serial.println("[CAL] IMU calibration (keep still)...");
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
        ahrs.calibrateIMU();
        xSemaphoreGive(i2cMutex);
    }

    Serial.println("[CAL] 2D magnetometer calibration (spin 360 deg on ground)...");
    calibrateMagnetometer2D(20000);

    Serial.println("[CAL] Waiting for AHRS to settle...");
    const float THRESHOLD = 0.5f;
    const int   REQUIRED  = 20;
    int stable = 0;
    float lastYaw = ahrs.getYaw();
    while (stable < REQUIRED) {
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            ahrs.update();
            float yaw = ahrs.getYaw();
            xSemaphoreGive(i2cMutex);
            if (fabsf(yaw - lastYaw) < THRESHOLD) stable++; else stable = 0;
            lastYaw = yaw;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    xEventGroupClearBits(sysEventGroup, EVT_CALIB_REQUEST);
    xEventGroupSetBits(sysEventGroup, EVT_CALIBRATED);
    Serial.println("[CAL] Done. System ready.");
    vTaskSuspend(NULL);
}

// ==================== PRINT ====================
void printTask(void *pvParameters) {
    for (;;) {
        if (isSystemReady()) {
            motionSensorPacket_t local;
            xSemaphoreTake(ahrsMutex, portMAX_DELAY);
            local = ahrsData;
            xSemaphoreGive(ahrsMutex);
            printAHRSPacket(local);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ==================== SERIAL ====================
void serialTask(void *pvParameters) {
    Serial.println("Serial task started.");
    for (;;) {
        if (Serial.available()) {
            String cmd = Serial.readStringUntil('\n');
            cmd.trim();
            if (cmd == "dumplog" || cmd == "printlog") dumpSpeedTestLogs();
            else if (cmd == "resetlog")                resetSpeedTestLogs();
            else if (cmd == "showbuffer")              printBufferLogs();
            else if (cmd == "speedtest" && !speedTestRunning) {
                speedTestMode = true;
                xSemaphoreGive(speedTestSemaphore);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// ==================== LOG BUFFER ====================
void resetSpeedTestLogs() { logBufferCount = 0; Serial.println("Speed test logs reset."); }

void printBufferLogs() {
    Serial.println("==== RAM Buffer Logs ====");
    if (logBufferCount == 0) { Serial.println("No logs."); return; }
    const char* typeStr[] = {"BACK","FWD","L_TURN","R_TURN"};
    for (uint8_t i = 0; i < logBufferCount; i++) {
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

    ahrsMutex          = xSemaphoreCreateMutex();
    sysPwrMutex        = xSemaphoreCreateMutex();
    speedTestSemaphore = xSemaphoreCreateBinary();
    sysEventGroup      = xEventGroupCreate();
    poseMutex          = xSemaphoreCreateMutex();
    plannerMutex       = xSemaphoreCreateMutex();
    finalMutex         = xSemaphoreCreateMutex();
    manualMutex        = xSemaphoreCreateMutex();
    obstacleMutex      = xSemaphoreCreateMutex();
    i2cMutex           = xSemaphoreCreateMutex();

    if (!ahrsMutex || !sysPwrMutex || !speedTestSemaphore || !sysEventGroup ||
        !poseMutex || !plannerMutex || !finalMutex || !manualMutex ||
        !obstacleMutex || !i2cMutex) {
        Serial.println("Mutex/EventGroup creation failed!");
        while (1);
    }

    if (!initAllHardware(&hardwareSensorStatus)) {
        Serial.printf("HW init failed (%d)\n", hardwareSensorStatus);
        while (1);
    }
    hardwareInitialized = true;
    xEventGroupSetBits(sysEventGroup, EVT_RUNNING);

    xTaskCreate(ahrsCalibrationTask, "Calibration",  2048, NULL, 8, NULL);
    xTaskCreate(tofTask,             "TOF",          4096, NULL, 7, &tofHandle);
    xTaskCreate(ahrsTask,            "AHRS",         2048, NULL, 6, &ahrsHandle);
    xTaskCreate(motionSensorTask,    "MotionSensor", 1024, NULL, 5, &motionSensorHandle);
    xTaskCreate(motionControllerTask,"MotionCtrl",   2048, NULL, 3, NULL);
    xTaskCreate(manualControlsTask,  "Manual",       2048, NULL, 3, NULL);
    xTaskCreate(powerTask,           "Power",        1024, NULL, 2, &powerHandle);
    // xTaskCreate(serialTask,          "Serial",       1024, NULL, 1, NULL);
    // xTaskCreate(printTask,           "Print",        2048, NULL, 1, &printHandle);

    Serial.println("All tasks created. Starting scheduler.");
    vTaskStartScheduler();
}

void loop() {}

// ==================== HARDWARE INIT ====================
bool initAllHardware(uint8_t* errorCode) {
    pinMode(LED_BUILTIN, OUTPUT);

    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(400000);
    Wire.setTimeout(20);
    // Cap per-transaction I2C stalls at 20 ms. Without this, an
    // unresponsive sensor makes the Adafruit/ST polling loop block for
    // ~40 s per sensor because each retry hits the HAL's 1 s timeout.
    // With 200 poll iterations × 20 ms = ~4 s worst case per sensor.


    delay(100);

    if (!ahrs.begin()) {
        Serial.println("AHRS init failed!");
        *errorCode = 1; return false;
    }
    Serial.println("IMU initialized.");

    // AHRS's BMI160/QMC5883 drivers call Wire.begin() again internally.
    // Re-apply the timeout in case the underlying implementation resets it.
    Wire.setTimeout(20);

    if (!initMotorDrivers()) {
        Serial.println("Motor driver init failed");
        *errorCode = 2; return false;
    }

    encoderManager.setDebounceBits(6);
    if (!encoderManager.addEncoder(ENCODER_PIN_1) ||
        !encoderManager.addEncoder(ENCODER_PIN_2) ||
        !encoderManager.addEncoder(ENCODER_PIN_3) ||
        !encoderManager.addEncoder(ENCODER_PIN_4)) { *errorCode = 3; return false; }
    if (!encoderManager.begin(5000, TIM4)) { *errorCode = 3; return false; }

    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(JOYSTICK_X, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);

    return true;
}

// ==================== MAG CALIBRATION ====================
void calibrateMagnetometer2D(int duration) {
    Serial.println("2D Mag Cal: Spin robot 360 deg on ground...");

    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
        ahrs.mag.startCalibration();
        xSemaphoreGive(i2cMutex);
    }

    const int stepDelayMs = 200;
    int steps = (duration / 2) / stepDelayMs;
    if (steps < 1) steps = 1;
    const float voltage = 8.0f;

    for (int dir = 0; dir < 2; dir++) {
        float lv = (dir == 0) ?  voltage : -voltage;
        float rv = (dir == 0) ? -voltage :  voltage;

        encoderManager.setDirection(0, lv >= 0);
        encoderManager.setDirection(1, lv >= 0);
        encoderManager.setDirection(2, rv >= 0);
        encoderManager.setDirection(3, rv >= 0);
        setLeftMotorsVoltage((int)lv);
        setRightMotorsVoltage((int)rv);

        for (int i = 0; i < steps; i++) {
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                ahrs.mag.updateCalibration();
                xSemaphoreGive(i2cMutex);
            }
            vTaskDelay(pdMS_TO_TICKS(stepDelayMs));
        }

        setLeftMotorsVoltage(0);
        setRightMotorsVoltage(0);
        encoderManager.printAllTicks();
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
        ahrs.mag.endCalibration();
        xSemaphoreGive(i2cMutex);
    }

    encoderManager.resetAllTicks();
    for (int i = 0; i < 4; i++) encoderManager.setDirection(i, 1);
    Serial.println("Mag Calibration done.");
    encoderManager.printDebugInfo();
}