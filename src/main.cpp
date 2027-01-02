#include "Arduino.h"
#include "Servo.h"
#include "math.h"

#define ENA 3 //MotorDriver output (PWM)
#define IN1 12 //MotorDriver output top-left
#define IN2 11 //MotorDriver output bottom-left
#define IN3 7 //MotorDriver output top-right
#define IN4 8 //MotorDriver output bottom-right
#define ENB 6 //MotorDriver output (PWM)
#define SERVO_PIN 9 // Servo output
#define ECHO_PIN 2 //Ultrasonic input
#define TRIGGER_PIN 10 //Ultrasonic output
#define BUZZER_PIN 4

constexpr float CLEARANCE = 30.0f; //centimeters
constexpr unsigned long ECHO_TIMEOUT_US = 25000UL; //microseconds
constexpr unsigned long MAX_FORWARD_DURATION_MS = 5000UL;
constexpr unsigned long UNSTUCK_TURN_DURATION_MS = 200UL;
constexpr unsigned long RECOVERY_RESET_MS = 2000UL;
constexpr unsigned long REVERSE_DURATION_MS = 400;
constexpr unsigned long TURN_DURATION_MS = 500;
int recoveryAttempts = 0;
int escapeAttempts = 0;
constexpr int maximumAttempts = 2;
constexpr int maximumEscapes = 5;
constexpr int MAX_SENSOR_ATTEMPTS = 3;
unsigned long forwardStartTime = 0;
unsigned long forwardElapsedTime = 0; 

//waypoint navigation
float currentX = 0;
float currentY = 0;
float currentHeading = 0;
float targetX = 400.0f;
float targetY = -20;

unsigned long movementStartTime = 0;

//still need to calibrate these measurements
constexpr float FORWARD_VELOCITY = 32.72f;
constexpr float BACKWARD_VELOCITY = 32.89f;
constexpr float LEFT_ANGULAR_VELOCITY = 60.0f;
constexpr float RIGHT_ANGULAR_VELOCITY = 60.0f;

constexpr float WAYPOINT_TOLERANCE = 10.0f;
constexpr float HEADING_TOLERANCE = 5.0f;

constexpr float DETOUR_DISTANCE = 40.0f;
float detourStartX = 0.0f;
float detourStartY = 0.0f;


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
    UNSTUCK,
    FAULT,
    ARRIVED,
    DETOURING
};

MotorState currentState = MotorState::STOP;
NavigationState navigationState = NavigationState::EXPLORING;
Servo scanner;

void stop();
int validateSpeed(int speed);
void setMovement(MotorState state, int speed);
float getDistance();
MotorState scanSurroundings();
float distanceToWaypoint();
float headingToWaypoint();
float headingError();
void updatePosition(float displacement);
void updateHeading(float rotation);
void updateOdometry();
bool waypointReached();
MotorState waypointDirection();
float distancefromDetourStart();
void startDetour();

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
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(TRIGGER_PIN, LOW);
    scanner.attach(SERVO_PIN);
    scanner.write(90);
    delay(200);
    stop();
}

void loop() {
    updateOdometry();

    switch (navigationState)
    {
        case NavigationState::EXPLORING:
        {
        if (waypointReached()) 
        { 
            stop();
            navigationState = NavigationState::ARRIVED;
            break;
        }    

        float distance = getDistance();
        updateOdometry();
        Serial.print("Front distance: ");
        Serial.println(distance);

        /*if (distance < 0)
        {
            stop();
            Serial.println("No echo - retrying");
            delay(100);
            return;
        } */
        if (distance > CLEARANCE || distance < 0) 
        { 
            if (waypointDirection() == MotorState::FORWARD)
            {
                setMovement(MotorState::FORWARD, 155); 
                forwardElapsedTime = millis() - forwardStartTime;
                if (forwardElapsedTime >= RECOVERY_RESET_MS)
                { recoveryAttempts = 0;}
            } else { 
                float error = headingError();
                 MotorState direction = waypointDirection();

                float angularVelocity = 
                    (direction == MotorState::LEFT)
                    ? LEFT_ANGULAR_VELOCITY : RIGHT_ANGULAR_VELOCITY;

                unsigned long turnTime = 
                    (unsigned long)((fabsf(error) / angularVelocity) * 1000.0f);

                setMovement(direction, 150);
                delay(turnTime);
                stop();
            }    
            
        }
        else {
            stop();
            navigationState = NavigationState::AVOIDING;
        }
        delay(100);
        break;
        }

        case NavigationState::AVOIDING:
        {
            stop();
            delay(500);
            MotorState decision = scanSurroundings();     
            if (decision == MotorState::BACKWARD) 
            { navigationState = NavigationState::RECOVERING; }
            else if (decision == MotorState::FORWARD)
            { startDetour(); }
            else if (decision == MotorState::LEFT || decision == MotorState::RIGHT)
            { 
            setMovement(decision, 150);
            delay(TURN_DURATION_MS);
            stop();
            startDetour();
            }
            else { navigationState = NavigationState::AVOIDING; }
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
            float distance = getDistance();
            if (distance < 0)
            {
                stop();
                navigationState = NavigationState::AVOIDING;
                break;
            }
            if (distance > CLEARANCE)
            { 
                escapeAttempts = 0;
                recoveryAttempts = 0;
                startDetour();
            }
            else {
            escapeAttempts++;
            if (escapeAttempts >= maximumEscapes)
            { navigationState = NavigationState::FAULT; }
            }
            break;
        }

        case NavigationState::UNSTUCK:
        {
            setMovement(MotorState::BACKWARD, 150);
            delay(REVERSE_DURATION_MS);
            stop();
            setMovement(MotorState::RIGHT, 150);
            delay(UNSTUCK_TURN_DURATION_MS);
            stop();
            navigationState = NavigationState::EXPLORING;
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

        case NavigationState::ARRIVED:
        {
            static bool arrived = false;
            if (!arrived) {
                Serial.print("We have arrived to the destination!");
                arrived = true;
            }
            stop();
            break;
        }

        case NavigationState::DETOURING:
        {
            if (waypointReached()) 
            {
                stop();
                navigationState = NavigationState::ARRIVED;
                break;
            }
            if (distancefromDetourStart() >= DETOUR_DISTANCE)
            {
                stop();
                navigationState = NavigationState::EXPLORING;
                break;
            }
            float distance = getDistance();
            updateOdometry();
            /*if (distance < 0)
            {
                stop();
                Serial.println("No echo - retrying");
                delay(100);
                return;
            } */
            if (distance > CLEARANCE || distance < 0) 
            { 
            setMovement(MotorState::FORWARD, 155); 
            forwardElapsedTime = millis() - forwardStartTime;
            if (forwardElapsedTime >= RECOVERY_RESET_MS)
            { recoveryAttempts = 0; }
            }
            else {
            stop();
            navigationState = NavigationState::AVOIDING;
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
    updateOdometry();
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
    if (currentState != MotorState::STOP)
    {
        stop();
        delay(50);
    }
    
    
    switch (state) {
        case MotorState::STOP:
        return;

        case MotorState::FORWARD:
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
        forwardStartTime = millis();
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
    movementStartTime = millis();
    currentState = state;

}


float getDistance() {
    int attempts = 0;
    while (attempts < MAX_SENSOR_ATTEMPTS) {
    digitalWrite(TRIGGER_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(TRIGGER_PIN, HIGH); //send a nut
    delayMicroseconds(20);
    digitalWrite(TRIGGER_PIN, LOW);
    unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
    if (duration > 0) {
        return (duration * 0.0343f) / 2.0f;
    } else {
        attempts++;
        delay(60);
    }
    }
    return -1.0f;
}

//test this when you wake up
MotorState scanSurroundings()
{
    scanner.write(180); //looks to the left 
    delay(1000);
    float leftDistance = getDistance(); 
    Serial.print("left Distance: ");
    Serial.println(leftDistance);
    scanner.write(0); //looks to the right
    delay(1000);
    float rightDistance = getDistance();
    Serial.print("right Distance: ");
    Serial.println(rightDistance);
    scanner.write(90);
    delay(500);
    float frontDistance = getDistance();
    Serial.print("Front Distance: ");
    Serial.println(frontDistance);
    float allDistances[3] = {
        leftDistance,
        rightDistance,
        frontDistance
    };
    float maximum_num = 0;
    for (const auto& num : allDistances) {    
        if (num > maximum_num) 
        { maximum_num = num; }
    }
    if (maximum_num <= 0) { return MotorState::STOP;}

    if (maximum_num <= CLEARANCE) { return MotorState::BACKWARD;} 
    else if (maximum_num == frontDistance) { return MotorState::FORWARD;}
    else if (maximum_num == leftDistance ) { return MotorState::LEFT;}
    else if (maximum_num == rightDistance) { return MotorState::RIGHT;}
    else { return MotorState::STOP; }
} 


//waypoint navigation functions
float distanceToWaypoint()
{
    float distanceX = (targetX - currentX) * (targetX - currentX);
    float distanceY = (targetY - currentY) * (targetY - currentY);
    return sqrtf(distanceX+distanceY);
}


float headingToWaypoint()
{
    float distanceX = targetX - currentX;
    float distanceY = targetY - currentY;
    float total = atan2f(distanceY, distanceX);
    return ((total * 180) / PI);
}


float headingError()
{
    float error = headingToWaypoint() - currentHeading;
    if (error >= 180) { error -= 360;}
    else if (error <= -180) { error += 360; }
    return error;
}

void updatePosition(float displacement) 
{
    float headingRadians = ((currentHeading * PI) / 180);
    currentX = currentX + displacement*cosf(headingRadians);
    currentY = currentY + displacement*sinf(headingRadians);
}


void updateHeading(float rotation)
{
    currentHeading = currentHeading + rotation;
    while (currentHeading < -180) { currentHeading += 360; }
    while (currentHeading > 180) { currentHeading -= 360; }
}


void updateOdometry()
{
    unsigned long currentTime = millis();
    float elapsedTime =  (currentTime - movementStartTime) / 1000.0f;
    if (currentState == MotorState::FORWARD) { updatePosition(FORWARD_VELOCITY*elapsedTime); }
    else if (currentState == MotorState::RIGHT) { updateHeading(-RIGHT_ANGULAR_VELOCITY*elapsedTime);}
    else if (currentState == MotorState::LEFT) { updateHeading(LEFT_ANGULAR_VELOCITY*elapsedTime);}
    else if (currentState == MotorState::BACKWARD) { updatePosition(-BACKWARD_VELOCITY*elapsedTime); }
    movementStartTime = currentTime;
}


bool waypointReached()
{
    return (distanceToWaypoint() <= WAYPOINT_TOLERANCE);
}

MotorState waypointDirection() 
{
    if (headingError() > HEADING_TOLERANCE) { return MotorState::LEFT;}
    else if (headingError() < -HEADING_TOLERANCE) { return MotorState::RIGHT;}
    else { return MotorState::FORWARD; }
}

float distancefromDetourStart()
{
    float newX = (currentX - detourStartX) * (currentX - detourStartX);
    float newY = (currentY - detourStartY) * (currentY - detourStartY);
    return sqrtf(newX + newY);
}


void startDetour()
{
    detourStartX = currentX;
    detourStartY = currentY;
    navigationState = NavigationState::DETOURING;
}


void arrivalSound()
{
    tone(BUZZER_PIN, 1000);
    delay(150);

    tone(BUZZER_PIN, 1500);
    delay(200);

    noTone(BUZZER_PIN);
}

//pio run --target upload
//pio device monitor --baud 9600