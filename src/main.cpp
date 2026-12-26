#include "Arduino.h"
#include "Servo.h"

#define ENA 3 //MotorDriver output (PWM)
#define IN1 12 //MotorDriver output top-left
#define IN2 11 //MotorDriver output bottom-left
#define IN3 7 //MotorDriver output top-right
#define IN4 8 //MotorDriver output bottom-right
#define ENB 6 //MotorDriver output (PWM)
#define SERVO_PIN 9 // Servo output
#define ECHO_PIN 2 //Ultrasonic input
#define TRIGGER_PIN 10 //Ultrasonic output

constexpr float CLEARANCE = 30.0f; //centimeters
constexpr unsigned long ECHO_TIMEOUT_US = 25000UL; //microseconds
constexpr unsigned long REVERSE_DURATION_MS = 400;
constexpr unsigned long TURN_DURATION_MS = 500;
int recoveryAttempts = 0;
int escapeAttempts = 0;
constexpr int maximumAttempts = 2;
constexpr int maximumEscapes = 5;
float duration, distance, leftDistance, rightDistance, frontDistance;

enum class MotorState
{
    STOP,
    FORWARD,
    BACKWARD,
    LEFT,
    RIGHT
};

enum class NavigationState 
{
    EXPLORING,
    AVOIDING,
    RECOVERING,
    ESCAPING,
    FAULT
};

MotorState currentState = MotorState::STOP;
NavigationState navigationState = NavigationState::EXPLORING;
Servo scanner;

void stop();
int validateSpeed(int speed);
void setMovement(MotorState state, int speed);
float getDistance();
MotorState scanSurroundings();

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
    scanner.attach(SERVO_PIN);
    scanner.write(90);
    delay(200);
    stop();
}

void loop() {
    
    switch (navigationState)
    {
        case NavigationState::EXPLORING:
        distance = getDistance();
        Serial.print("Front distance: ");
        Serial.println(distance);
        if (distance < 0)
        {
            stop();
            Serial.println("No echo - retrying");
            delay(100);
            return;
        }
        if (distance > CLEARANCE) 
        { 
            recoveryAttempts = 0;
            setMovement(MotorState::FORWARD, 155); }
        else {
            stop();
            navigationState = NavigationState::AVOIDING;
        }
        delay(100);
        break;

        case NavigationState::AVOIDING:
        {
        stop();
        delay(500);
        MotorState decision = scanSurroundings();
        if (decision == MotorState::BACKWARD)
        { navigationState = NavigationState::RECOVERING; }
        /*else if (decision == MotorState::STOP)
        {
            stop();
            delay(500);        
        } */
        else { 
            setMovement(decision, 150);
            delay(500);
            stop();
            navigationState = NavigationState::EXPLORING;
        }
        break;
        }

        case NavigationState::RECOVERING:
        {
            if (recoveryAttempts >= maximumAttempts)
            {
               stop(); 
               navigationState = NavigationState::ESCAPING; 
            } else {
                setMovement(MotorState::BACKWARD, 150);
                delay(REVERSE_DURATION_MS);
                recoveryAttempts++;
                stop();
                navigationState = NavigationState::AVOIDING;
            }
            break;
        }

        case NavigationState::ESCAPING:
        {
            setMovement(MotorState::RIGHT, 150);
            delay(200);
            stop();
            distance = getDistance();
            if (distance < 0)
            {
                navigationState = NavigationState::FAULT;
                return;
            }
            if (distance > CLEARANCE)
            { 
                escapeAttempts = 0;
                recoveryAttempts = 0;
                navigationState = NavigationState::EXPLORING;
            }
            else {
            escapeAttempts++;
            if (escapeAttempts >= maximumEscapes)
            { navigationState = NavigationState::FAULT; }
            }
            break;
        }

        case NavigationState::FAULT:
        {
            static bool faultReported = false;
            stop();
            if (!faultReported) {
            Serial.print("Failure: requires manual intervention!");
            faultReported = true;
            }
            break;
        }

        default:
        stop();
        navigationState = NavigationState::FAULT;
        break;

    }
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
    if (speed == 0 || state == MotorState::STOP) { 
        stop();
        return; 
    }
    if (state == currentState)
    { 
        analogWrite(ENA, speed);
        analogWrite(ENB, speed);
        return; 
    }
    
    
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
    duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
    if (duration == 0) { return 400.0f; }
    distance = (duration * .0343) / 2;
    return (duration * .0343) / 2; //our distance in cm 
    //distance = speed / time;
}

//test this when you wake up
MotorState scanSurroundings()
{
    scanner.write(180); //looks to the left 
    delay(1000);
    leftDistance = getDistance(); 
    Serial.print("left Distance: ");
    Serial.println(leftDistance);
    scanner.write(0); //looks to the right
    delay(1000);
    rightDistance = getDistance();
    Serial.print("right Distance: ");
    Serial.println(rightDistance);
    scanner.write(90);
    delay(200);
    //just a placeholder, will add switch rn
    if (leftDistance >= CLEARANCE && leftDistance >= rightDistance) { return MotorState::LEFT;}
    else if (rightDistance >= CLEARANCE) { return MotorState::RIGHT;}
    else { return MotorState::BACKWARD;}
} 


//pio run --target upload
//pio device monitor --baud 9600