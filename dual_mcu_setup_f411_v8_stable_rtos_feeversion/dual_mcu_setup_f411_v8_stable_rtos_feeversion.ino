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

// ==================== POSE ESTIMATOR DATA (unused, but kept) ====================
struct Pose {
    float x;
    float y;
    float theta;
    uint32_t timestamp_ms;
};
Pose currentPose;
SemaphoreHandle_t poseMutex;

// ==================== PLANNER COMMAND (unused) ====================
struct PlannerCommand {
    float linear;
    float angular;
    float heading_deg;
    bool valid;
    uint32_t timestamp_ms;
};
PlannerCommand plannerCmd;
SemaphoreHandle_t plannerMutex;

// ==================== FINAL COMMAND (unused) ====================
struct FinalCommand {
    float linear;
    float angular;
    uint8_t mode;
    uint32_t timestamp_ms;
};
FinalCommand finalCmd;
SemaphoreHandle_t finalMutex;

// ==================== MANUAL COMMAND ====================
struct ManualCommand {
    float linear = 0.0f;   // m/s
    float angular = 0.0f;  // rad/s
    bool active = false;
};
ManualCommand manualCmd;
SemaphoreHandle_t manualMutex;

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





PCF8574 pcf8574(0x27);
int xshutPins[4] = {7, 6, 3, 2};
uint8_t sensorAddresses[4] = {0x30, 0x31, 0x32, 0x33};

Adafruit_VL53L0X lox[4];
bool sensorReady[4] = {false, false, false, false};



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
void motionControllerTask(void *pvParameters);
void manualControlsTask(void *pvParameters);
void tofsensorsTask(void *pvParameters);


// Helper: map float from one range to another
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ==================== TASKS ====================
void tofsensorsTask(void *pvParameters) {

    Serial.print("Initializing PCF8574... ");
    if (!pcf8574.begin()) {
        Serial.println("OK");
    } else {
        Serial.println("FAILED");
        while (1);
    }

    // Disable all sensors
    for (int i = 0; i < 4; i++) pcf8574.write(xshutPins[i], LOW);
    delay(100);

    for (int i = 0; i < 4; i++) {
        pcf8574.write(xshutPins[i], HIGH);
        delay(50);
        Serial.print("Init physical sensor ");
        Serial.print(i);
        Serial.print(" at 0x");
        Serial.print(sensorAddresses[i], HEX);
        Serial.print(" ... ");
        if (lox[i].begin(sensorAddresses[i])) {
        Serial.println("OK");
        sensorReady[i] = true;
        lox[i].configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_ACCURACY);
        } else {
        Serial.println("FAILED");
        sensorReady[i] = false;
        }
        delay(10);
    }
    const uint8_t task_period = 100;
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(task_period);
    for(;;) {
        if (!isSystemReady()) {
            lastWake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        vTaskDelayUntil(&lastWake, period);
    }
}
// ---------- Manual Controls Task (Proportional Joystick, Single Command) ----------
void manualControlsTask(void *parameters) {
    pinMode(JOYSTICK_X, INPUT_ANALOG);
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);

    analogReadResolution(10);

    const int CENTER = 512;
    const int DEADZONE = 20;
    const float MAX_LINEAR_SPEED = 0.5f;
    const float MIN_LINEAR_SPEED = 0.1f;
    const float MAX_ANGULAR_SPEED = 1.0f;

    int xRaw = 0, yRaw = 0;
    uint32_t lastPrint = 0;

    for (;;) {
        xRaw = 0;
        yRaw = 0;
        for (int i = 0; i < 5; i++) {
            xRaw += analogRead(JOYSTICK_X);
            yRaw += analogRead(JOYSTICK_Y);
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        xRaw /= 5;
        yRaw /= 5;

        int x = (abs(xRaw - CENTER) < DEADZONE) ? CENTER : xRaw;
        int y = (abs(yRaw - CENTER) < DEADZONE) ? CENTER : yRaw;

        // ---- Determine active command (only one at a time) ----
        float linear = 0.0f;
        float angular = 0.0f;

        if (x > CENTER + DEADZONE) {           // right turn
            angular = mapFloat(x, CENTER + DEADZONE, 1023, 0.0f, -MAX_ANGULAR_SPEED);
            linear = 0.0f;
        } else if (x < CENTER - DEADZONE) {    // left turn
            angular = mapFloat(x, CENTER - DEADZONE, 0, 0.0f, +MAX_ANGULAR_SPEED);
            linear = 0.0f;
        } else if (y > CENTER + DEADZONE) {    // forward
            linear = mapFloat(y, CENTER + DEADZONE, 1023, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED);
            angular = 0.0f;
        } else if (y < CENTER - DEADZONE) {    // backward
            linear = mapFloat(y, CENTER - DEADZONE, 0, -MIN_LINEAR_SPEED, -MAX_LINEAR_SPEED);
            angular = 0.0f;
        } else {
            linear = 0.0f;
            angular = 0.0f;
        }

        // Store into manualCmd
        xSemaphoreTake(manualMutex, portMAX_DELAY);
        manualCmd.linear = linear;
        manualCmd.angular = angular;
        manualCmd.active = (linear != 0.0f) || (angular != 0.0f);
        xSemaphoreGive(manualMutex);

        if (millis() - lastPrint > 500) {
            lastPrint = millis();
            Serial.printf("Joystick: X=%d Y=%d | lin=%.2f m/s, ang=%.2f rad/s | active=%d\n",
                          x, y, linear, angular, manualCmd.active);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ---------- Motion Controller Task (20 Hz) – Encoderless ----------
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

    // Heading setpoint management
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

        float yawRad = localData.yaw * DEG_TO_RAD;
        float yawRateFiltered_rad = localData.yawRateFiltered * DEG_TO_RAD;

        if (fabsf(yawRateFiltered_rad) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        } else if (fabsf(yawRateFiltered_rad) < HYST_OUT && fabsf(last_yawRate) < HYST_IN) {
            yawRateFiltered_rad = 0.0f;
        }
        last_yawRate = yawRateFiltered_rad;

        // Initial heading lock after calibration
        if (!headingInitialized) {
            motionController.setHeadingSetpoint(yawRad, true);
            motionController.setStraight(0);
            headingInitialized = true;
            lastCmdWasAngular = false;
            Serial.println("Heading locked to current yaw after calibration.");
        }

        // Read manual command
        ManualCommand cmd;
        xSemaphoreTake(manualMutex, portMAX_DELAY);
        cmd = manualCmd;
        xSemaphoreGive(manualMutex);

        // Determine control mode: angular priority
        if (fabs(cmd.angular) > 0.01f) {
            // Pure rotation
            if (!lastCmdWasAngular) {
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

        // Update motion controller (encoder parameters are dummy zeros)
        float motorsVolt[2] = {0.0f, 0.0f};
        motionController.update(0.0f, 0.0f, yawRad, yawRateFiltered_rad, dt, motorsVolt);

        // Apply motor voltages directly (motor C left, motor D right)
        setLeftMotorsVoltage(motorsVolt[0]);
        setRightMotorsVoltage(motorsVolt[1]);

        // Optional debug print (uncomment if needed)
        // uint32_t now = millis();
        // if (now - lastPrintMs >= 1000) {
        //     lastPrintMs = now;
        //     Serial.printf("MCtrl: dt=%.3f yaw=%.2f yawRate=%.2f V_L=%.2f V_R=%.2f\n",
        //                   dt, localData.yaw, localData.yawRateFiltered,
        //                   motorsVolt[0], motorsVolt[1]);
        //     Serial.flush();
        // }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------- Motion Sensor Task (5 ms) – IMU only ----------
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

        // Encoders are not used, but we can still read them for debugging (optional)
        localData.encoder_ticks[0] = 0;
        localData.encoder_ticks[1] = 0;
        localData.encoder_ticks[2] = 0;
        localData.encoder_ticks[3] = 0;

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
        analogReadResolution(10);   // 10-bit for battery scaling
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
    calibrateMagnetometer2D(20000);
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
    Serial.println("Calibration complete. System ready.");
    vTaskSuspend(NULL);
}

// ---------- Print Task (prints IMU data every second) ----------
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

// ---------- Serial Task (debug commands) ----------
void serialTask(void *pvParameters) {
    Serial.println("Serial task started.");
    for (;;) {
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
    manualMutex = xSemaphoreCreateMutex();

    if (!ahrsMutex || !sysPwrMutex || !speedTestSemaphore || !sysEventGroup ||
        !poseMutex || !plannerMutex || !finalMutex || !manualMutex) {
        Serial.println("Mutex/EventGroup creation failed!");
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
    xTaskCreate(manualControlsTask, "Manual", 2048, NULL, 3, NULL);
    xTaskCreate(serialTask, "Serial", 1024, NULL, 0, NULL);
    xTaskCreate(printTask, "Print", 2048, NULL, 0, &printHandle);



    Serial.println("All tasks created.");
    vTaskStartScheduler();
}

void loop() {
    // Not used
}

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
    // STMPWMTimer::debug();  // can keep if needed
    encoderManager.setDebounceBits(6);
    if(!encoderManager.addEncoder(ENCODER_PIN_1) ||
       !encoderManager.addEncoder(ENCODER_PIN_2) ||
       !encoderManager.addEncoder(ENCODER_PIN_3) ||
       !encoderManager.addEncoder(ENCODER_PIN_4)) {
        *errorCode = 3; return false;
    }
    if(!encoderManager.begin(5000, TIM2)) {
        *errorCode = 3; return false;
    }
    pinMode(JOYSTICK_Y, INPUT_ANALOG);
    pinMode(JOYSTICK_X, INPUT_ANALOG);
    pinMode(SWITCH, INPUT_PULLUP);

    return true;
}

// ==================== FIXED MAG CALIBRATION ====================
void calibrateMagnetometer2D(int duration) {
    Serial.println("2D Mag Cal: Spin robot 360°...");
    ahrs.mag.startCalibration();
    const int stepDelayMs = 200;
    int steps = (duration/2) / stepDelayMs;
    if (steps < 1) steps = 1;
    float voltage = 8;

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