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

float duration, distance;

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
float getDistance();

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
    distance = getDistance();
    if (distance > 25) 
    { setMovement(MotorState::FORWARD, 155); }
    else { stop(); }
    Serial.print("Distance: ");
    Serial.println(distance);
    delay(100);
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


float getDistance() {
    digitalWrite(TRIGGER_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(TRIGGER_PIN, HIGH); //send a nut
    delayMicroseconds(20);
    digitalWrite(TRIGGER_PIN, LOW);
    duration = pulseIn(ECHO_PIN, HIGH);
    distance = (duration * .0343) / 2;
    return (duration * .0343) / 2; //our distance in cm 
    //distance = speed / time;
}

//pio run --target upload
//pio device monitor --baud 9600