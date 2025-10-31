/**
 * @file config.h
 * @brief Configuration header file for ESP32 Autonomous Car
 * @version 1.0
 * @date 2025
 * 
 * This file contains all configurable parameters for the autonomous car project.
 * Modify these values according to your hardware setup and requirements.
 */

#ifndef CONFIG_H
#define CONFIG_H

// ================================
// WIFI CONFIGURATION
// ================================
#define CONFIG_WIFI_SSID "*****************"
#define CONFIG_WIFI_PASSWORD "***********"
#define CONFIG_WIFI_TIMEOUT_MS 20000

// ================================
// MQTT CONFIGURATION
// ================================
#define CONFIG_MQTT_SERVER "****************"
#define CONFIG_MQTT_PORT 1883
#define CONFIG_MQTT_CLIENT_ID "ESP32_CAR"
#define CONFIG_MQTT_KEEPALIVE 60
#define CONFIG_MQTT_TIMEOUT_MS 10000

// MQTT Topics
#define TOPIC_CONTROL "esp32car/control"
#define TOPIC_STATUS "esp32car/status"
#define TOPIC_SENSORS_FRONT "esp32car/sensors/front"
#define TOPIC_SENSORS_LEFT "esp32car/sensors/left"
#define TOPIC_SENSORS_RIGHT "esp32car/sensors/right"

// ================================
// HARDWARE PIN DEFINITIONS
// ================================

// Ultrasonic Sensors
#define PIN_TRIG_FRONT 19
#define PIN_ECHO_FRONT 18
#define PIN_TRIG_LEFT 5
#define PIN_ECHO_LEFT 17
#define PIN_TRIG_RIGHT 16
#define PIN_ECHO_RIGHT 13

// Stepper Motors
#define PIN_ENABLE_MOTORS 12
#define PIN_LEFT_STEP 26
#define PIN_LEFT_DIR 33
#define PIN_RIGHT_STEP 32
#define PIN_RIGHT_DIR 27

// ================================
// MOTION PARAMETERS
// ================================
#define MOTOR_ACCELERATION 800.0f
#define STEPS_PER_METER 26000L
#define TURN_STEPS 700L
#define MANUAL_STEP 2000L
#define SPEED_SLOW 300.0f
#define SPEED_FAST 2000.0f
#define SPEED_MANUAL 2200.0f

// ================================
// SENSOR PARAMETERS
// ================================
#define ULTRASONIC_TIMEOUT_US 20000
#define DISTANCE_THRESHOLD_CM 15
#define MIN_DISTANCE_CM 2
#define BLOCKED_THRESHOLD 50
#define MAX_SENSOR_RANGE_CM 400

// ================================
// TIMING PARAMETERS
// ================================
#define SENSOR_READ_INTERVAL_MS 100
#define MQTT_PUBLISH_INTERVAL_MS 1000
#define OBSTACLE_AVOID_DELAY_MS 200
#define MECHANICAL_SETTLE_DELAY_MS 50

// ================================
// SYSTEM PARAMETERS
// ================================
#define SERIAL_BAUD_RATE 115200
#define WATCHDOG_TIMEOUT_MS 30000
#define MAIN_LOOP_DELAY_MS 10

// ================================
// DEBUG CONFIGURATION
// ================================
#define DEBUG_ENABLED 1
#define DEBUG_SENSORS 0
#define DEBUG_MOTORS 0
#define DEBUG_MQTT 1

#if DEBUG_ENABLED
    #define DEBUG_PRINT(x) Serial.print(x)
    #define DEBUG_PRINTLN(x) Serial.println(x)
    #define DEBUG_PRINTF(format, ...) Serial.printf(format, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(x)
    #define DEBUG_PRINTLN(x)
    #define DEBUG_PRINTF(format, ...)
#endif

// ================================
// FEATURE FLAGS
// ================================
#define ENABLE_OTA_UPDATES 0
#define ENABLE_WEB_SERVER 0
#define ENABLE_SPIFFS 0
#define ENABLE_PREFERENCES 0

// ================================
// SAFETY PARAMETERS
// ================================
#define EMERGENCY_STOP_ENABLED 1
#define AUTO_RESTART_ON_FAILURE 1
#define MOTOR_TIMEOUT_MS 5000
#define CONNECTION_RETRY_ATTEMPTS 3

#endif // CONFIG_H
