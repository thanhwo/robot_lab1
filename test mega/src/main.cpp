#include <Arduino.h>
#include "Config.h"

enum RobotState
{
    GO_FORWARD = 0,
    TURN_LEFT  = 1,
    TURN_RIGHT = 2,
    STOP       = 3,
    BACKWARD   = 4
};

RobotState state = STOP;

GY271 gy271(
    -927.5,
    -945.5,
    1.03897,
    0.96385,
    0.1
);

Sonar sonar(
    trigPinRight, echoPinRight,
    trigPinDiaR,  echoPinDiaR,
    trigPinMid,   echoPinMid,
    trigPinDiaL,  echoPinDiaL,
    trigPinLeft,  echoPinLeft
);

Motor motor(
    ENA,
    IN1,
    IN2,
    ENB,
    IN3,
    IN4
);

Encoder encoder(
    ENC_Left_C1,
    ENC_Left_C2,
    ENC_Right_C1,
    ENC_Right_C2
);
#define UART_SEND_INTERVAL 10

#define UART_TIMEOUT 500

unsigned long lastUARTSend = 0;
unsigned long lastCMDReceived = 0;

// Buffer nhận UART
#define RX_BUFFER_SIZE 64

char rxBuffer[RX_BUFFER_SIZE];
uint8_t rxIndex = 0;
int *distance = nullptr;
// Khai báo hàm
void readEncoderLeft();
void readEncoderRight();

void updateMarvelmind();
void updateSonar();

void sendUART();
void receiveUART();

void processCommand(char *buffer);

void foundObject();
void robotMove(RobotState currentState, int leftPWM, int rightPWM);

void printDebugInfo();


void readEncoderLeft()
{
    encoder.readLeft();
}


void readEncoderRight()
{
    encoder.readRight();
}

void setup()
{
    Serial.begin(115200);
    Serial2.begin(115200);
    marvelmind.begin(115200);
 
    sonar.begin();
    distance = sonar.getArray();

    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    motor.begin();

    pinMode(ENC_Left_C1, INPUT_PULLUP);
    pinMode(ENC_Left_C2, INPUT_PULLUP);

    pinMode(ENC_Right_C1, INPUT_PULLUP);
    pinMode(ENC_Right_C2, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENC_Left_C1), readEncoderLeft, RISING);

    attachInterrupt(digitalPinToInterrupt(ENC_Right_C1), readEncoderRight, RISING);

    encoder.begin();
    gy271.begin();
    state = STOP;

    pwmA = 0;
    pwmB = 0;

    motor.stop();

    lastCMDReceived = millis();
}

void loop()
{
    updateMarvelmind();
 
    receiveUART();
 
    updateSonar();
 
    if (state == GO_FORWARD)
    {
        foundObject();
    }
 
    if (millis() - lastCMDReceived > UART_TIMEOUT)
    {
        state = STOP;
        pwmA = 0;
        pwmB = 0;
    }

    robotMove(
        state,
        pwmA,
        pwmB
    );

    sendUART();
}

void updateMarvelmind()
{
    marvelmind.update();

    if (marvelmind.available())
    {
        marvelID = marvelmind.getAddress();

        marvelX = marvelmind.getX();
        marvelY = marvelmind.getY();
        marvelZ = marvelmind.getZ();

        // Serial.print("Marvelmind | ID: ");
        // Serial.print(marvelID);
        // Serial.print(" | X: ");
        // Serial.print(marvelX, 3);
        // Serial.print(" | Y: ");
        // Serial.print(marvelY, 3);
        // Serial.print(" | Z: ");
        // Serial.println(marvelZ, 3);
    }
}

void updateSonar()
{
    sonar.scan();

    distance = sonar.getArray();
}

void sendUART()
{
    unsigned long now = millis();

    if (now - lastUARTSend < UART_SEND_INTERVAL)
        return;

    lastUARTSend = now;

    Serial2.print("ENC,");

    Serial2.print(encoder.getLeft());
    Serial2.print(",");

    Serial2.print(encoder.getRight());
    Serial2.print(",");

    Serial2.print(gy271.getFilteredAngle(), 2);
    Serial2.print(",");

    Serial2.print(marvelID);
    Serial2.print(",");

    Serial2.print((long)marvelX);
    Serial2.print(",");

    Serial2.print((long)marvelY);
    Serial2.print(",");

    Serial2.print((long)marvelZ);

    Serial2.print("\n");
}

void receiveUART()
{
    while (Serial2.available())
    {
        char c = Serial2.read();

        // Kết thúc frame

        if (c == '\n')
        {
            rxBuffer[rxIndex] = '\0';

            if (rxIndex > 0)
            {
                processCommand(rxBuffer);
            }

            rxIndex = 0;
        }

        // Bỏ qua CR
        else if (c == '\r')
        {
            continue;
        }

        // Nhận dữ liệu
        else
        {
            if (rxIndex < RX_BUFFER_SIZE - 1)
            {
                rxBuffer[rxIndex++] = c;
            }
            else
            {
                // Buffer overflow
                rxIndex = 0;
            }
        }
    }
}

//PROCESS CMD
void processCommand(char *buffer)
{
    int pwmLeft;
    int pwmRight;
    int commandState;

    // Parse
    int result = sscanf(
        buffer,
        "CMD,%d,%d,%d",
        &pwmLeft,
        &pwmRight,
        &commandState
    );

    if (result != 3)
    {
        return;
    }

    pwmA = constrain(pwmLeft, 0, 255);

    pwmB = constrain(pwmRight, 0, 255);
    
    // Kiểm tra state
    if (commandState >= GO_FORWARD && commandState <= BACKWARD) {
        state = (RobotState)commandState;
    }
    else {
        state = STOP;
    }

    // Cập nhật timeout
    lastCMDReceived = millis();

    // Debug
    // Serial.print("CMD | PWM L: ");
    // Serial.print(pwmA);

    // Serial.print(" | PWM R: ");
    // Serial.print(pwmB);

    // Serial.print(" | State: ");
    // Serial.println((int)state);
}

// OBSTACLE AVOIDANCE
void foundObject() {
    // Không có vật cản phía trước
    if (distance[2] > SAFE_DISTANCE &&
        distance[1] > SAFE_DISTANCE &&
        distance[3] > SAFE_DISTANCE) {
        state = GO_FORWARD;
        return;
    }
    // Vật cản giữa
    if (distance[2] <= SAFE_DISTANCE)
    {
        int leftSpace = distance[3] + distance[4];

        int rightSpace = distance[1] + distance[0];

        if (leftSpace >= rightSpace) {
            state = TURN_LEFT;
        }
        else {
            state = TURN_RIGHT;
        }
        return;
    }
    // Vật cản chéo trái
    if (distance[3] <= SAFE_DISTANCE)
    {
        int leftSpace = distance[4];

        int rightSpace = distance[1] + distance[0];

        if (leftSpace >= rightSpace) {
            state = TURN_LEFT;
        }
        else {
            state = TURN_RIGHT;
        }
        return;
    }
    // Vật cản chéo phải
    if (distance[1] <= SAFE_DISTANCE)
    {
        int leftSpace =
            distance[3] +
            distance[4];

        int rightSpace =
            distance[0];


        if (leftSpace >= rightSpace)
        {
            state = TURN_LEFT;
        }
        else
        {
            state = TURN_RIGHT;
        }

        return;
    }

    // Vật cản sát bên phải
    if (distance[0] < 10)
    {
        state = TURN_LEFT;
        return;
    }

    // Vật cản sát bên trái
    if (distance[4] < 10)
    {
        state = TURN_RIGHT;
        return;
    }
}

// ROBOT MOVEMENT
void robotMove(RobotState currentState, int leftPWM, int rightPWM)
{
    switch (currentState)
    {
        case GO_FORWARD:
            motor.forward(leftPWM, rightPWM);
            break;

        case TURN_LEFT:
            motor.turnLeft(leftPWM, rightPWM);
            break;

        case TURN_RIGHT:
            motor.turnRight(leftPWM, rightPWM);
            break;

        case STOP:
            motor.stop();
            break;

        case BACKWARD:
            motor.backward(leftPWM, rightPWM);
            break;

        default:
            motor.stop();
            break;
    }
}
// DEBUG

void printDebugInfo()
{
    Serial.print("Encoder L: ");
    Serial.print(encoder.getLeft());

    Serial.print(" | Encoder R: ");
    Serial.print(encoder.getRight());

    Serial.print(" | Angle: ");
    Serial.print(gy271.getFilteredAngle(), 2);

    Serial.print(" | State: ");
    Serial.print((int)state);

    Serial.print(" | PWM L: ");
    Serial.print(pwmA);

    Serial.print(" | PWM R: ");
    Serial.println(pwmB);
}
