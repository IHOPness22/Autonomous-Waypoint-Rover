#include "Arduino.h"

#define ENA 3 //MotorDriver output (PWM)
#define IN1 12 //MotorDriver output
#define IN2 11 //MotorDriver output
#define IN3 7 //MotorDriver output
#define IN4 8 //MotorDriver output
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

void moveForward(int speed);
void moveBackward(int speed);
void turnLeft(int speed);
void turnRight(int speed);
void stop();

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

void moveForward(int speed) 
{
    int s = speed;
    if (s > 255) { s = 255; }
    if (s <= 0) { 
        stop();
        return; 
    }
    stop();
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENA, s);
    analogWrite(ENB, s);
    currentState = MotorState::FORWARD;
}