#include <Arduino.h>
#include "Config.h"

struct RobotPose
{
    float x;        // m
    float y;        // m
    float heading;  // degree, hệ toàn cục
};
#define NUM_GOALS 10

float x0[NUM_GOALS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.4f, 0.8f, 1.2f};
float y0[NUM_GOALS] = {1.5f, 1.3f, 1.1f, 0.9f, 0.7f, 0.5f, 0.3f, 0.3f, 0.3f, 0.3f};
int currentGoal = 0;

RobotPose robotPose = {0.0f, 0.0f, 0.0f};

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
// ============================================================
// UART FRAME TEST
// ============================================================
unsigned long lastCMDReceived = 0;
unsigned long lastUARTSend = 0;

// ============================================================
// UART RX FREQUENCY
// ============================================================
unsigned long uartRxCount = 0;
unsigned long lastUartFreqTime = 0;
float uartRxFrequency = 0.0f;   // Hz
// ============================================================
// UART START FLAG
// ============================================================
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

void sendUART();
void receiveUART();

void updateUARTFrequency();

void processCommand(char *buffer);

bool avoidObstacle();
void robotMove(RobotState currentState, int leftPWM, int rightPWM);

void moveGoal(float x_goal, float y_goal);
void printDebugInfo();

void updateRobotPose();

bool calibrateHeading();

float normalizeAngle180(float angle);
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
    // ========================================================
    // 1. NHẬN DỮ LIỆU UART
    // ========================================================
    receiveUART();

    // Đo tần số UART
    updateUARTFrequency();


    // ========================================================
    // 2. CHƯA NHẬN UART -> DỪNG ROBOT
    // ========================================================
    if (!uartStarted)
    {
        state = STOP;
        pwmA = 0;
        pwmB = 0;

        motor.stop();

        return;
    }


    // ========================================================
    // 3. TÍNH THỜI GIAN VÒNG ĐIỀU KHIỂN
    // ========================================================

    unsigned long now = millis();

    if (lastControlTime == 0)
    {
        lastControlTime = now;
        controlDt = 0.01f;
    }
    else
    {
        controlDt = (now - lastControlTime) / 1000.0f;
        lastControlTime = now;

        if (controlDt <= 0.0f || controlDt > 0.1f)
        {
            controlDt = 0.01f;
        }
    }


    // ========================================================
    // 4. KIỂM TRA UART TIMEOUT
    // ========================================================

    if (now - lastCMDReceived > UART_TIMEOUT)
    {
        state = STOP;
        pwmA = 0;
        pwmB = 0;

        motor.stop();

        Serial.println("UART TIMEOUT -> STOP");

        return;
    }


    // ========================================================
    // 5. ĐIỀU KHIỂN THEO GOAL
    // ========================================================

    if (currentGoal < NUM_GOALS)
    {
        moveGoal(x0[currentGoal], y0[currentGoal]);
    }
    else
    {
        state = STOP;

        pwmA = 0;
        pwmB = 0;
    }


    // ========================================================
    // 6. ĐIỀU KHIỂN MOTOR
    // ========================================================

    robotMove(state, pwmA, pwmB);


    // ========================================================
    // 7. GỬI DỮ LIỆU VỀ ESP32
    // ========================================================

    sendUART();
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

void sendUART()
{
    unsigned long now = millis();

    if (now - lastUARTSend < UART_SEND_INTERVAL)
    {
        return;
    }

    lastUARTSend = now;


    Serial2.print("ENC,");

    Serial2.print(robotPose.x, 3);
    Serial2.print(",");

    Serial2.print(robotPose.y, 3);
    Serial2.print(",");

    Serial2.print(
        gy271.getFilteredAngle(),
        2
    );

    Serial2.print(",");

    Serial2.print(marvelID);
    Serial2.print(",");

    Serial2.print(pwmA);
    Serial2.print(",");

    Serial2.println(pwmB);
}

void updateUARTFrequency()
{
    unsigned long now = millis();

    // Đo mỗi 1 giây
    if (now - lastUartFreqTime >= 1000)
    {
        uartRxFrequency = uartRxCount * 1000.0f /
                          (now - lastUartFreqTime);

        Serial.print("UART RX Frequency = ");
        Serial.print(uartRxFrequency, 2);
        Serial.println(" Hz");

        // Reset bộ đếm
        uartRxCount = 0;
        lastUartFreqTime = now;
    }
}

void receiveUART()
{
    while (Serial2.available())
    {
        char c = Serial2.read();
        if (c == '\n')
        {
            rxBuffer[rxIndex] = '\0';
            if (rxIndex > 0)
            {
                processCommand(rxBuffer);
            }

            rxIndex = 0;
        }
        else if (c == '\r')
        {
            continue;
        }
        else
        {
            if (rxIndex < RX_BUFFER_SIZE - 1)
            {
                rxBuffer[rxIndex++] = c;
            }
            else
            {
                rxIndex = 0;
            }
        }
    }
}

//PROCESS CMD
void processCommand(char *buffer)
{
    // Serial.print("RX = [");
    // Serial.print(buffer);
    // Serial.println("]");

    char *p;

    // -------------------------
    // X
    // -------------------------
    p = strstr(buffer, "X = ");

    if (p == nullptr)
    {
        Serial.println("ERROR: Khong tim thay X");
        return;
    }

    x1 = atof(p + 4);

    // -------------------------
    // Y
    // -------------------------
    p = strstr(buffer, "Y = ");

    if (p == nullptr)
    {
        Serial.println("ERROR: Khong tim thay Y");
        return;
    }

    y1 = atof(p + 4);

    // -------------------------
    // ANGLE
    // -------------------------
    p = strstr(buffer, "ANGLE = ");

    if (p == nullptr)
    {
        Serial.println("ERROR: Khong tim thay ANGLE");
        return;
    }

    heading1 = atof(p + 8);

    // -------------------------
    // UART OK
    // -------------------------
    // UART OK
    // UART OK
    lastCMDReceived = millis();

    // Đánh dấu đã nhận được UART hợp lệ
    uartStarted = true;

    // Đếm frame UART hợp lệ
    uartRxCount++;
    // Serial.println(">>> UART OK");

    // Serial.print("X = ");
    // Serial.println(x1, 3);

    // Serial.print("Y = ");
    // Serial.println(y1, 3);

    // Serial.print("ANGLE = ");
    // Serial.println(heading1, 3);
}
// OBSTACLE AVOIDANCE
bool avoidObstacle()
{
    if (distance == nullptr)
    {
        return false;
    }


    // ========================================================
    // ĐỌC TRẠNG THÁI CÁC SONAR
    // ========================================================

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


    // ========================================================
    // KHÔNG CÓ VẬT CẢN
    // ========================================================

    if (!obsMid &&
        !obsDiagRight &&
        !obsDiagLeft &&
        !obsRight &&
        !obsLeft)
    {
        return false;
    }


    // ========================================================
    // TÍNH KHÔNG GIAN HAI BÊN
    // ========================================================

    int spaceLeft =
        distance[3] +
        distance[4];

    int spaceRight =
        distance[1] +
        distance[0];


    // ========================================================
    // QUYẾT ĐỊNH HƯỚNG NÉ
    // ========================================================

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


    // ========================================================
    // PWM NÉ
    // ========================================================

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
void updatePose()
{
    // ESP32 gửi X, Y theo cm
    // Mega sử dụng mét

    robotPose.x = x1 / 100.0f;
    robotPose.y = y1 / 100.0f;

    // ESP32 gửi degree
    // Chuyển sang radian để dùng với atan2(), PI...

    robotPose.heading = heading1 * PI / 180.0f;
}
void moveGoal(float x_goal, float y_goal)
{
    // ========================================================
    // 1. CẬP NHẬT POSE
    // ========================================================

    updatePose();

    float x = robotPose.x;
    float y = robotPose.y;

    // robotPose.heading đang là RADIAN
    float currentHeading = robotPose.heading;


    // ========================================================
    // 2. VECTOR TỪ ROBOT -> GOAL
    // ========================================================

    float dx = x_goal - x;
    float dy = y_goal - y;


    // ========================================================
    // 3. KHOẢNG CÁCH TỚI GOAL
    // ========================================================

    float distanceGoal = sqrt(
        dx * dx +
        dy * dy
    );


    // ========================================================
    // 4. KIỂM TRA ĐÃ TỚI GOAL
    // ========================================================

    if (distanceGoal <= GOAL_TOLERANCE)
    {

        // Reset PID
        headingIntegral = 0.0f;
        previousHeadingError = 0.0f;

        Serial.print(">>> REACHED GOAL ");
        Serial.print(currentGoal);
        Serial.print(" : (");
        Serial.print(x_goal, 3);
        Serial.print(", ");
        Serial.print(y_goal, 3);
        Serial.println(") <<<");

        // Chuyển sang goal tiếp theo
        currentGoal++;

        return;
    }


    // ========================================================
    // 5. HEADING MỤC TIÊU
    // ========================================================

    float targetHeading = atan2(dy, dx);

    targetHeading = normalizeAngle180(targetHeading);


    // ========================================================
    // 6. SAI SỐ HEADING
    // ========================================================

    float headingError =
        normalizeAngle180(
            targetHeading - currentHeading
        );


    // ========================================================
    // 7. BASE PWM THEO KHOẢNG CÁCH
    // ========================================================

    int basePWM =
        MIN_PWM +
        (int)(20.0f * distanceGoal);

    basePWM = constrain(
        basePWM,
        MIN_PWM,
        MAX_PWM
    );


    // ========================================================
    // 8. PID HEADING
    // ========================================================

    headingIntegral +=
        headingError * controlDt;


    // Anti-windup
    headingIntegral = constrain(
        headingIntegral,
        -100.0f,
        100.0f
    );


    // Derivative
    float headingDerivative = 0.0f;

    if (controlDt > 0.0f)
    {
        headingDerivative = (headingError - previousHeadingError)/ controlDt;
    }


    // PID
    float correction =
        KP_HEADING * headingError +
        KI_HEADING * headingIntegral +
        KD_HEADING * headingDerivative;


    previousHeadingError = headingError;


    // ========================================================
    // 9. GIỚI HẠN CORRECTION
    // ========================================================

    correction = constrain(correction, -100.0f, 100.0f);

    // 10. TÍNH PWM 2 BÁNH
    int rawPWM_A = (int)(basePWM - correction);
    int rawPWM_B = (int)(basePWM + correction);

    // Giới hạn theo cả hai chiều
    rawPWM_A = constrain(rawPWM_A, -MAX_PWM, MAX_PWM);
    rawPWM_B = constrain(rawPWM_B, -MAX_PWM, MAX_PWM);

    pwmA = rawPWM_A;
    pwmB = rawPWM_B;

    // 11. CHẠY THẲNG
    state = GO_FORWARD;
    // DEBUG
    // Serial.print("Goal ");
    // Serial.print(currentGoal);

    // Serial.print(" | X=");
    // Serial.print(x, 3);

    // Serial.print(" | Y=");
    // Serial.print(y, 3);

    // Serial.print(" | D=");
    // Serial.print(distanceGoal, 3);

    // Serial.print(" | Target=");
    // Serial.print(targetHeading * 180.0f / PI, 2);

    // Serial.print(" | Current=");
    // Serial.print(currentHeading * 180.0f / PI, 2);

    // Serial.print(" | Error=");
    // Serial.print(headingError * 180.0f / PI, 2);

    // Serial.print(" | PWM=");
    // Serial.print(pwmA);

    // Serial.print(",");
    // Serial.println(pwmB);
}

float normalizeAngle180(float angle)
{
    while (angle > PI) angle -= TWO_PI;
    while (angle < -PI) angle += TWO_PI;
    return angle;
}