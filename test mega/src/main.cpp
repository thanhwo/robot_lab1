#include <Arduino.h>
#include "Config.h"

#define NUM_GOALS 10

float x0[NUM_GOALS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.4f, 0.8f, 1.2f};
float y0[NUM_GOALS] = {1.5f, 1.3f, 1.1f, 0.9f, 0.7f, 0.5f, 0.3f, 0.3f, 0.3f, 0.3f};
int currentGoal = 0;

RobotPose robotPose = {0.0f, 0.0f, 0.0f};

UARTManager uart(Serial2, 115200);

RobotState state = STOP;

Navigation navigation(
    KP_HEADING,
    KI_HEADING,
    KD_HEADING,
    MIN_PWM,
    MAX_PWM,
    GOAL_TOLERANCE
);

GY271 gy271(
    -1031.5,
    -1764.5,
    1.02455,
    0.97660,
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

float controlDt = 0.01f;

float headingIntegral = 0.0f;
float previousHeadingError = 0.0f;

unsigned long lastControlTime = 0;
// UART FRAME TEST
unsigned long lastCMDReceived = 0;
unsigned long lastUARTSend = 0;

// UART RX FREQUENCY
unsigned long uartRxCount = 0;
unsigned long lastUartFreqTime = 0;
float uartRxFrequency = 0.0f;   // Hz
// UART START FLAG
bool uartStarted = false;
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

bool avoidObstacle();
void robotMove(RobotState currentState, int leftPWM, int rightPWM);


//========================================
void readEncoderLeft() {
    encoder.readLeft();
}

void readEncoderRight() {
    encoder.readRight();
}

void setup()
{
    Serial.begin(115200);
    marvelmind.begin(115200);
    uart.begin();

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
    // 1. UART RECEIVE
    uart.update();

    // 2. CHƯA NHẬN ĐƯỢC UART
    if (!uart.hasStarted())
    {
        state = STOP;

        pwmA = 0;
        pwmB = 0;

        motor.stop();

        return;
    }

    // 3. UART TIMEOUT
    if (uart.isTimeout(UART_TIMEOUT))
    {
        state = STOP;

        pwmA = 0;
        pwmB = 0;

        motor.stop();

        Serial.println("UART TIMEOUT -> STOP");

        return;
    }

    // 4. TÍNH DT CHO PID
    unsigned long now = millis();

    if (lastControlTime == 0)
    {
        lastControlTime = now;

        controlDt = 0.01f;
    }
    else
    {
        controlDt =
            (now - lastControlTime) / 1000.0f;

        lastControlTime = now;

        if (controlDt <= 0.0f ||
            controlDt > 0.1f)
        {
            controlDt = 0.01f;
        }
    }

    // 5. LẤY POSE TỪ UART
    robotPose.x =
        uart.getX() / 100.0f;

    robotPose.y =
        uart.getY() / 100.0f;

    robotPose.heading =
        uart.getHeading() * PI / 180.0f;

    // 6. CẬP NHẬT NAVIGATION
    navigation.setPose(robotPose);

    navigation.setDt(controlDt);

    // 7. ĐIỀU HƯỚNG TỚI GOAL
    if (currentGoal < NUM_GOALS)
    {
        bool reached =
            navigation.moveToGoal(
                x0[currentGoal],
                y0[currentGoal],
                pwmA,
                pwmB,
                state
            );

            // ĐÃ TỚI GOAL
        if (reached)
        {
            Serial.print(">>> REACHED GOAL: ");
            Serial.println(currentGoal);

            currentGoal++;

            // Reset PWM
            pwmA = 0;
            pwmB = 0;

            // Nếu vẫn còn goal
            if (currentGoal < NUM_GOALS)
            {
                Serial.print(">>> NEXT GOAL: ");
                Serial.println(currentGoal);
            }
            else
            {
                Serial.println(">>> ALL GOALS REACHED");

                state = STOP;
            }
        }
    }
    else
    {
        state = STOP;

        pwmA = 0;
        pwmB = 0;
    }

    // 8. SONAR
    updateSonar();

    // 9. OBSTACLE AVOIDANCE
    if (avoidObstacle())
    {
        // avoidObstacle() đã thay đổi:
        // state
        // pwmA
        // pwmB
    }

    // 10. MOTOR
    robotMove(state, pwmA, pwmB);

    // 11. UART SEND
    uart.send(
        robotPose.x,
        robotPose.y,
        robotPose.heading,
        marvelID,
        pwmA,
        pwmB
    );
}

void updateMarvelmind()
{
    marvelmind.update();

    
        marvelID = marvelmind.getAddress();
    
        marvelX = marvelmind.getX();
        marvelY = marvelmind.getY();
    // if(marvelID == 2) {
    //     // Serial.print("ID: ");
    //     // Serial.print(marvelID);

    //     // Serial.print(" | ");
    //     // Serial.print(marvelX, 3);

    //     // Serial.print(" | ");
    //     // Serial.print(marvelY, 3);

    //     // Serial.print(" | ");
    //     // Serial.println(gy271.getFilteredAngle());
    //     // Serial.print(" | Z: ");
    //     // Serial.println(marvelZ, 3);
    // }
}

void updateSonar() {
    sonar.scan();
    distance = sonar.getArray();
}

// OBSTACLE AVOIDANCE
bool avoidObstacle()
{
    if (distance == nullptr)
    {
        return false;
    }

    // ĐỌC TRẠNG THÁI CÁC SONAR
    bool obsMid =
        (distance[2] > 0 &&
         distance[2] <= SAFE_DISTANCE);

    bool obsDiagRight =
        (distance[1] > 0 &&
         distance[1] <= SAFE_DISTANCE);

    bool obsDiagLeft =
        (distance[3] > 0 &&
         distance[3] <= SAFE_DISTANCE);

    bool obsRight =
        (distance[0] > 0 &&
         distance[0] < 12);

    bool obsLeft =
        (distance[4] > 0 &&
         distance[4] < 12);

    // KHÔNG CÓ VẬT CẢN
    if (!obsMid &&
        !obsDiagRight &&
        !obsDiagLeft &&
        !obsRight &&
        !obsLeft)
    {
        return false;
    }

    // TÍNH KHÔNG GIAN HAI BÊN
    int spaceLeft =
        distance[3] +
        distance[4];

    int spaceRight =
        distance[1] +
        distance[0];

    // QUYẾT ĐỊNH HƯỚNG NÉ
    if (obsDiagRight && !obsDiagLeft)
    {
        // Vật cản bên phải
        // -> né sang trái

        state = TURN_LEFT;
    }
    else if (obsDiagLeft && !obsDiagRight)
    {
        // Vật cản bên trái
        // -> né sang phải

        state = TURN_RIGHT;
    }
    else
    {
        // Vật cản chính diện
        // -> chọn bên rộng hơn

        if (spaceLeft >= spaceRight)
        {
            state = TURN_LEFT;
        }
        else
        {
            state = TURN_RIGHT;
        }
    }


    // PWM NÉ
    pwmA = AVOID_PWM;
    pwmB = AVOID_PWM;

    return true;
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