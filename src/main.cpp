#include "Arduino.h"

#define ENA 3 //MotorDriver output (PWM)
#define IN1 12 //MotorDriver output top-left
#define IN2 11 //MotorDriver output bottom-left
#define IN3 7 //MotorDriver output top-right
#define IN4 8 //MotorDriver output bottom-right
#define ENB 6 //MotorDriver output (PWM)
#define SERVO_PIN 9 // Servo output
#define ECHO_PIN 2 //Ultrasonic input
#define TRIGGER_PIN 10 //Ultrasonic output

enum class MotorState
{
    STOP,
    FORWARD,
    BACKWARD,
    LEFT,
    RIGHT
};

MotorState currentState = MotorState::STOP;

void stop();
int validateSpeed(int speed);
void setMovement(MotorState state, int speed);

void setup() {
    Serial.begin(9600);
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    pinMode(ENB, OUTPUT);
    pinMode(SERVO_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    pinMode(TRIGGER_PIN, OUTPUT);
    digitalWrite(TRIGGER_PIN, LOW);
    stop();
}

void loop() {
    setMovement(MotorState::FORWARD, 150);
    delay(2000);
    stop();
    delay(1000);
    setMovement(MotorState::BACKWARD, 150);
    delay(2000);
    stop();
    delay(1000);
    setMovement(MotorState::LEFT, 150);
    delay(1000);
    stop();
    delay(1000);
    setMovement(MotorState::RIGHT, 150);
    delay(1000);
    stop();
    delay(1000);
}

int validateSpeed(int speed)
{
    if (speed > 255) { return 255; }
    if (speed <= 0) { return 0; }
    return speed;
}

void stop()
{
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    currentState = MotorState::STOP;
}

void setMovement(MotorState state, int speed)
{
    speed = validateSpeed(speed);
    if (speed == 0) { 
        stop();
        return; 
    }
    stop();
    
    switch (state) {
        case MotorState::STOP:
        return;

        case MotorState::FORWARD:
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
        break;

        case MotorState::BACKWARD:
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
        break;

        case MotorState::LEFT:
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
        break;

        case MotorState::RIGHT:
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
        break;

        default:
        return;

    }

    analogWrite(ENA, speed);
    analogWrite(ENB, speed);
    currentState = state;

}
