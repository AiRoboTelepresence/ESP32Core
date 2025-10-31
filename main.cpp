/**
 * @file main.cpp
 * @brief ESP32 Autonomous Car with MQTT Control
 * @version 1.0
 * @date 2025
 * 
 * This project implements an autonomous ESP32-based car with:
 * - MQTT remote control capabilities
 * - Ultrasonic obstacle avoidance
 * - Stepper motor control
 * - Manual and automatic driving modes
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <AccelStepper.h>
#include "config.h"

// Logging tag
static const char* TAG = "ESP32_CAR";

// System State
typedef enum {
    CAR_STATE_DISABLED,
    CAR_STATE_MANUAL,
    CAR_STATE_AUTO
} car_state_t;

typedef struct {
    car_state_t state;
    bool motors_enabled;
    int blocked_counter;
    unsigned long last_sensor_read;
    unsigned long last_mqtt_publish;
} car_status_t;

// Global Variables
WiFiClient esp_client;
PubSubClient mqtt_client(esp_client);
AccelStepper left_motor(AccelStepper::DRIVER, PIN_LEFT_STEP, PIN_LEFT_DIR);
AccelStepper right_motor(AccelStepper::DRIVER, PIN_RIGHT_STEP, PIN_RIGHT_DIR);

car_status_t car_status = {
    .state = CAR_STATE_DISABLED,
    .motors_enabled = false,
    .blocked_counter = 0,
    .last_sensor_read = 0,
    .last_mqtt_publish = 0
};

/**
 * @brief Read distance from ultrasonic sensor with error handling
 * @param trig_pin Trigger pin number
 * @param echo_pin Echo pin number
 * @return Distance in centimeters (0 if error or out of range)
 */
long read_ultrasonic_distance(int trig_pin, int echo_pin) {
    // Ensure trigger pin is low
    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2);
    
    // Send trigger pulse
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin, LOW);
    
    // Measure echo duration with timeout
    long duration = pulseIn(echo_pin, HIGH, ULTRASONIC_TIMEOUT_US);
    
    if (duration == 0) {
        // Timeout occurred
        return 0;
    }
    
    // Convert to distance in centimeters
    long distance = duration * 0.034 / 2;
    
    // Return 0 for unrealistic readings
    if (distance < 0 || distance > 400) {
        return 0;
    }
    
    return distance;
}

/**
 * @brief Execute motor movement with blocking wait
 * @param left_steps Steps for left motor
 * @param right_steps Steps for right motor
 */
void execute_movement(long left_steps, long right_steps) {
    left_motor.moveTo(left_motor.currentPosition() + left_steps);
    right_motor.moveTo(right_motor.currentPosition() + right_steps);
    
    while (left_motor.distanceToGo() != 0 || right_motor.distanceToGo() != 0) {
        left_motor.run();
        right_motor.run();
        
        // Allow other tasks to run
        yield();
    }
    
    delay(50); // Small delay for mechanical settling
}

/**
 * @brief Scale value by percentage
 * @param value Original value
 * @param percent Percentage (0-100)
 * @return Scaled value
 */
long scale_value(long value, int percent) {
    return (value * percent) / 100;
}

/**
 * @brief Enable stepper motors
 */
void enable_motors() {
    digitalWrite(PIN_ENABLE_MOTORS, LOW);
    car_status.motors_enabled = true;
    Serial.println("Motors enabled");
}

/**
 * @brief Disable stepper motors
 */
void disable_motors() {
    digitalWrite(PIN_ENABLE_MOTORS, HIGH);
    car_status.motors_enabled = false;
    Serial.println("Motors disabled");
}

/**
 * @brief Stop all motor movement immediately
 */
void emergency_stop() {
    left_motor.stop();
    right_motor.stop();
    disable_motors();
    Serial.println("Emergency stop executed");
}

/**
 * @brief Move forward for specified distance and speed
 * @param steps Number of steps to move
 * @param speed Motor speed
 */
void move_forward(long steps, float speed) {
    if (car_status.state == CAR_STATE_DISABLED) return;
    
    enable_motors();
    left_motor.setMaxSpeed(speed);
    right_motor.setMaxSpeed(speed);
    execute_movement(steps, steps);
}

/**
 * @brief Move backward for specified distance and speed
 * @param steps Number of steps to move
 * @param speed Motor speed
 */
void move_backward(long steps, float speed) {
    if (car_status.state == CAR_STATE_DISABLED) return;
    
    enable_motors();
    left_motor.setMaxSpeed(speed);
    right_motor.setMaxSpeed(speed);
    execute_movement(-steps, -steps);
}

/**
 * @brief Pivot left (turn in place)
 * @param steps Number of steps for turn
 * @param speed Motor speed
 */
void pivot_left(long steps, float speed) {
    if (car_status.state == CAR_STATE_DISABLED) return;
    
    enable_motors();
    left_motor.setMaxSpeed(speed);
    right_motor.setMaxSpeed(speed);
    execute_movement(-steps, steps);
}

/**
 * @brief Pivot right (turn in place)
 * @param steps Number of steps for turn
 * @param speed Motor speed
 */
void pivot_right(long steps, float speed) {
    if (car_status.state == CAR_STATE_DISABLED) return;
    
    enable_motors();
    left_motor.setMaxSpeed(speed);
    right_motor.setMaxSpeed(speed);
    execute_movement(steps, -steps);
}

/**
 * @brief Autonomous forward movement with variable speed
 */
void auto_move_forward() {
    // Start slow, then accelerate
    move_forward(scale_value(STEPS_PER_METER, 20), SPEED_SLOW);
    move_forward(STEPS_PER_METER - scale_value(STEPS_PER_METER, 20), SPEED_FAST);
}

/**
 * @brief Autonomous left turn
 */
void auto_turn_left() {
    pivot_left(TURN_STEPS, SPEED_FAST);
}

/**
 * @brief Autonomous right turn
 */
void auto_turn_right() {
    pivot_right(TURN_STEPS, SPEED_FAST);
}

/**
 * @brief Autonomous backward movement
 */
void auto_move_backward() {
    move_backward(STEPS_PER_METER, SPEED_FAST);
}

/**
 * @brief Process incoming MQTT control messages
 * @param topic MQTT topic
 * @param payload Message payload
 * @param length Message length
 */
void mqtt_callback(char* topic, byte* payload, unsigned int length) {
    // Convert payload to string
    char message[length + 1];
    memcpy(message, payload, length);
    message[length] = '\0';
    
    Serial.printf("MQTT received - Topic: %s, Message: %s\n", topic, message);
    
    if (strcmp(topic, TOPIC_CONTROL) != 0) {
        return; // Ignore messages from other topics
    }
    
    // Process control commands
    if (strcmp(message, "start") == 0) {
        car_status.state = CAR_STATE_AUTO;
        Serial.println("Car started in AUTO mode");
        
    } else if (strcmp(message, "stop") == 0) {
        car_status.state = CAR_STATE_DISABLED;
        emergency_stop();
        Serial.println("Car stopped");
        
    } else if (strcmp(message, "mode:manual") == 0) {
        car_status.state = CAR_STATE_MANUAL;
        emergency_stop();
        Serial.println("Switched to MANUAL mode");
        
    } else if (strcmp(message, "mode:auto") == 0) {
        car_status.state = CAR_STATE_AUTO;
        emergency_stop();
        Serial.println("Switched to AUTO mode");
        
    } else if (car_status.state == CAR_STATE_MANUAL) {
        // Manual control commands
        if (strcmp(message, "U") == 0) {
            move_forward(MANUAL_STEP, SPEED_MANUAL);
        } else if (strcmp(message, "D") == 0) {
            move_backward(MANUAL_STEP, SPEED_MANUAL);
        } else if (strcmp(message, "L") == 0) {
            pivot_left(MANUAL_STEP / 2, SPEED_MANUAL);
        } else if (strcmp(message, "R") == 0) {
            pivot_right(MANUAL_STEP / 2, SPEED_MANUAL);
        } else if (strcmp(message, "S") == 0) {
            emergency_stop();
        } else {
            Serial.printf("Unknown manual command: %s\n", message);
        }
    } else {
        Serial.printf("Command ignored - Car state: %d\n", car_status.state);
    }
}

/**
 * @brief Connect to WiFi network with timeout
 * @return true if connected successfully, false otherwise
 */
bool wifi_connect() {
    Serial.printf("Connecting to WiFi network: %s\n", CONFIG_WIFI_SSID);
    
    WiFi.mode(WIFI_STA);
    WiFi.begin(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);
    
    unsigned long start_time = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (millis() - start_time > CONFIG_WIFI_TIMEOUT_MS) {
            Serial.println("WiFi connection timeout");
            return false;
        }
        delay(500);
        Serial.print(".");
    }
    
    Serial.println();
    Serial.printf("WiFi connected! IP address: %s\n", WiFi.localIP().toString().c_str());
    return true;
}

/**
 * @brief Connect to MQTT broker with retry logic
 * @return true if connected successfully, false otherwise
 */
bool mqtt_connect() {
    if (mqtt_client.connected()) {
        return true;
    }
    
    Serial.printf("Connecting to MQTT broker: %s:%d\n", CONFIG_MQTT_SERVER, CONFIG_MQTT_PORT);
    
    unsigned long start_time = millis();
    while (!mqtt_client.connected()) {
        if (millis() - start_time > CONFIG_MQTT_TIMEOUT_MS) {
            Serial.println("MQTT connection timeout");
            return false;
        }
        
        if (mqtt_client.connect(CONFIG_MQTT_CLIENT_ID)) {
            Serial.println("MQTT connected!");
            
            // Subscribe to control topic
            if (mqtt_client.subscribe(TOPIC_CONTROL)) {
                Serial.printf("Subscribed to topic: %s\n", TOPIC_CONTROL);
            } else {
                Serial.println("Failed to subscribe to control topic");
            }
            
            // Publish status
            mqtt_client.publish(TOPIC_STATUS, "online");
            return true;
        } else {
            Serial.printf("MQTT connection failed, rc=%d. Retrying in 2 seconds...\n", mqtt_client.state());
            delay(2000);
        }
    }
    
    return false;
}

/**
 * @brief Publish sensor data to MQTT
 * @param front_dist Front sensor distance
 * @param left_dist Left sensor distance  
 * @param right_dist Right sensor distance
 */
void publish_sensor_data(long front_dist, long left_dist, long right_dist) {
    if (!mqtt_client.connected()) {
        return;
    }
    
    // Publish individual sensor readings
    mqtt_client.publish(TOPIC_SENSORS_FRONT, String(front_dist).c_str());
    mqtt_client.publish(TOPIC_SENSORS_LEFT, String(left_dist).c_str());
    mqtt_client.publish(TOPIC_SENSORS_RIGHT, String(right_dist).c_str());
    
    // Publish combined sensor data as JSON
    char sensor_json[200];
    snprintf(sensor_json, sizeof(sensor_json), 
             "{\"front\":%ld,\"left\":%ld,\"right\":%ld,\"state\":%d,\"motors\":%s}",
             front_dist, left_dist, right_dist, car_status.state,
             car_status.motors_enabled ? "true" : "false");
    
    mqtt_client.publish(TOPIC_STATUS, sensor_json);
}

/**
 * @brief Perform obstacle avoidance logic
 * @param front_dist Front sensor distance
 * @param left_dist Left sensor distance
 * @param right_dist Right sensor distance
 */
void handle_obstacle_avoidance(long front_dist, long left_dist, long right_dist) {
    // Check for sensor timeouts/errors
    if (front_dist == 0) {
        car_status.blocked_counter++;
    } else {
        car_status.blocked_counter = 0;
    }
    
    // Emergency maneuver if blocked for too long or surrounded
    if (car_status.blocked_counter > BLOCKED_THRESHOLD ||
        ((front_dist > MIN_DISTANCE_CM && front_dist < DISTANCE_THRESHOLD_CM) &&
         (left_dist > MIN_DISTANCE_CM && left_dist < DISTANCE_THRESHOLD_CM) &&
         (right_dist > MIN_DISTANCE_CM && right_dist < DISTANCE_THRESHOLD_CM))) {
        
        Serial.println("Emergency avoidance: backing up and turning");
        car_status.blocked_counter = 0;
        
        move_backward(MANUAL_STEP, SPEED_FAST);
        delay(500);
        
        // Turn towards the side with more space
        if (left_dist > right_dist) {
            pivot_left(TURN_STEPS, SPEED_FAST);
        } else {
            pivot_right(TURN_STEPS, SPEED_FAST);
        }
        delay(OBSTACLE_AVOID_DELAY_MS);
        
    } else if (left_dist > MIN_DISTANCE_CM && left_dist < DISTANCE_THRESHOLD_CM) {
        // Obstacle on the left
        Serial.println("Obstacle on left: backing up and turning right");
        move_backward(MANUAL_STEP, SPEED_FAST);
        delay(300);
        pivot_right(TURN_STEPS, SPEED_FAST);
        delay(OBSTACLE_AVOID_DELAY_MS);
        
    } else if (right_dist > MIN_DISTANCE_CM && right_dist < DISTANCE_THRESHOLD_CM) {
        // Obstacle on the right
        Serial.println("Obstacle on right: backing up and turning left");
        move_backward(MANUAL_STEP, SPEED_FAST);
        delay(300);
        pivot_left(TURN_STEPS, SPEED_FAST);
        delay(OBSTACLE_AVOID_DELAY_MS);
        
    } else if (front_dist > MIN_DISTANCE_CM && front_dist < DISTANCE_THRESHOLD_CM) {
        // Obstacle in front
        Serial.println("Obstacle in front: backing up and turning");
        move_backward(MANUAL_STEP, SPEED_FAST);
        delay(300);
        
        // Choose turn direction based on side clearance
        if (left_dist > right_dist) {
            pivot_left(TURN_STEPS, SPEED_FAST);
        } else {
            pivot_right(TURN_STEPS, SPEED_FAST);
        }
        delay(OBSTACLE_AVOID_DELAY_MS);
        
    } else {
        // Path is clear, move forward
        auto_move_forward();
    }
}

void setup() {
    // Initialize serial communication
    Serial.begin(115200);
    delay(1000);
    Serial.println();
    Serial.println("=== ESP32 Autonomous Car Starting ===");
    
    // Initialize GPIO pins
    Serial.println("Initializing GPIO pins...");
    
    // Ultrasonic sensor pins
    pinMode(PIN_TRIG_FRONT, OUTPUT);
    pinMode(PIN_ECHO_FRONT, INPUT);
    pinMode(PIN_TRIG_LEFT, OUTPUT);
    pinMode(PIN_ECHO_LEFT, INPUT);
    pinMode(PIN_TRIG_RIGHT, OUTPUT);
    pinMode(PIN_ECHO_RIGHT, INPUT);
    
    // Motor control pins
    pinMode(PIN_ENABLE_MOTORS, OUTPUT);
    disable_motors(); // Start with motors disabled
    
    // Initialize stepper motors
    Serial.println("Configuring stepper motors...");
    left_motor.setAcceleration(MOTOR_ACCELERATION);
    right_motor.setAcceleration(MOTOR_ACCELERATION);
    left_motor.setMaxSpeed(SPEED_FAST);
    right_motor.setMaxSpeed(SPEED_FAST);
    
    // Connect to WiFi
    if (!wifi_connect()) {
        Serial.println("Failed to connect to WiFi. Restarting...");
        ESP.restart();
    }
    
    // Setup MQTT
    mqtt_client.setServer(CONFIG_MQTT_SERVER, CONFIG_MQTT_PORT);
    mqtt_client.setCallback(mqtt_callback);
    mqtt_client.setKeepAlive(CONFIG_MQTT_KEEPALIVE);
    
    // Connect to MQTT broker
    if (!mqtt_connect()) {
        Serial.println("Failed to connect to MQTT broker. Continuing without MQTT...");
    }
    
    Serial.println("=== Setup Complete ===");
    Serial.println("Car is ready. Send 'start' command to begin operation.");
}

/**
 * @brief Arduino main loop function
 */
void loop() {
    // Maintain MQTT connection
    if (!mqtt_client.connected()) {
        mqtt_connect();
    }
    mqtt_client.loop();
    
    // Check WiFi connection
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi disconnected. Attempting reconnection...");
        if (!wifi_connect()) {
            delay(5000);
            return;
        }
    }
    
    unsigned long current_time = millis();
    
    // Read sensors at specified interval
    if (current_time - car_status.last_sensor_read >= SENSOR_READ_INTERVAL_MS) {
        car_status.last_sensor_read = current_time;
        
        // Read all ultrasonic sensors
        long front_dist = read_ultrasonic_distance(PIN_TRIG_FRONT, PIN_ECHO_FRONT);
        long left_dist = read_ultrasonic_distance(PIN_TRIG_LEFT, PIN_ECHO_LEFT);
        long right_dist = read_ultrasonic_distance(PIN_TRIG_RIGHT, PIN_ECHO_RIGHT);
        
        // Publish sensor data at specified interval
        if (current_time - car_status.last_mqtt_publish >= MQTT_PUBLISH_INTERVAL_MS) {
            car_status.last_mqtt_publish = current_time;
            publish_sensor_data(front_dist, left_dist, right_dist);
        }
        
        // Execute autonomous behavior if enabled
        if (car_status.state == CAR_STATE_AUTO) {
            handle_obstacle_avoidance(front_dist, left_dist, right_dist);
        }
    }
    
    // Small delay to prevent excessive CPU usage
    delay(10);
}