#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

//=====================================================
// MAC ESP32 GATEWAY / ROBOT
//=====================================================

uint8_t receiverMAC[] = {
    0x94, 0xB9, 0x7E, 0xFB, 0x23, 0xF0
};

//=====================================================
// ROBOT PARAMETERS
//=====================================================

const float PPR = 374.0;

const float WHEEL_DIAMETER = 0.065;   // m

const float WHEEL_CIRCUMFERENCE =
    PI * WHEEL_DIAMETER;

const float WHEEL_BASE = 0.175;       // m

//=====================================================
// ODOMETRY
//=====================================================

int32_t lastEncoderLeft = 0;
int32_t lastEncoderRight = 0;

uint32_t lastTime = 0;

float vLeft = 0.0;
float vRight = 0.0;

float linearVelocity = 0.0;
float angularVelocity = 0.0;

//=====================================================
// ROBOT STATE
//=====================================================

enum RobotState
{
    GO_FORWARD,
    TURN_LEFT,
    TURN_RIGHT,
    STOP,
    BACKWARD
};

//=====================================================
// DATA STRUCTURES
//
// PHẢI GIỐNG ESP32 GATEWAY
//=====================================================

#pragma pack(push, 1)

typedef struct
{
    int32_t encoderLeft;
    int32_t encoderRight;

    float angle;

    uint8_t id;

    int32_t x;
    int32_t y;
    int32_t z;

} OdomData;

typedef struct
{
    uint8_t state;

} ControlData;

#pragma pack(pop)

//=====================================================
// DATA
//=====================================================

OdomData odom;

ControlData control;

//=====================================================
// FUNCTION
//=====================================================

bool controlRobot(char cmd);

void calculateVelocity();

//=====================================================
// ESP-NOW SEND CALLBACK
//=====================================================

void OnDataSent(
    const uint8_t *mac_addr,
    esp_now_send_status_t status)
{
    /*
     * Không Serial.print quá nhiều ở callback.
     *
     * Callback có thể được gọi rất nhanh.
     */
}

//=====================================================
// ESP-NOW RECEIVE CALLBACK
//=====================================================

void OnDataRecv(
    const uint8_t *mac,
    const uint8_t *incomingData,
    int len)
{
    //=================================================
    // CHECK SIZE
    //=================================================

    if (len != sizeof(OdomData))
    {
        Serial.print("Invalid ODOM size: ");
        Serial.println(len);

        return;
    }

    //=================================================
    // COPY DATA
    //=================================================

    memcpy(
        &odom,
        incomingData,
        sizeof(OdomData)
    );

    //=================================================
    // VELOCITY
    //=================================================

    calculateVelocity();

    //=================================================
    // SEND ODOM
    //
    // Format:
    //
    // ODOM,L,R,angle,id,x,y,z
    //
    // x,y,z -> meter
    //=================================================

    Serial.print("ODOM,");

    Serial.print(odom.encoderLeft);
    Serial.print(",");

    Serial.print(odom.encoderRight);
    Serial.print(",");

    Serial.print(odom.angle, 2);
    Serial.print(",");

    Serial.print(odom.id);
    Serial.print(",");

    Serial.print((float)odom.x / 1000.0, 3);
    Serial.print(",");

    Serial.print((float)odom.y / 1000.0, 3);
    Serial.print(",");

    Serial.print((float)odom.z / 1000.0, 3);

    Serial.print(",");

    // Velocity
    Serial.print(vLeft, 3);
    Serial.print(",");

    Serial.print(vRight, 3);
    Serial.print(",");

    Serial.print(linearVelocity, 3);
    Serial.print(",");

    Serial.println(angularVelocity, 3);
}

//=====================================================
// CALCULATE VELOCITY
//=====================================================

void calculateVelocity()
{
    uint32_t now = millis();

    //=================================================
    // FIRST FRAME
    //=================================================

    if (lastTime == 0)
    {
        lastTime = now;

        lastEncoderLeft =
            odom.encoderLeft;

        lastEncoderRight =
            odom.encoderRight;

        return;
    }

    //=================================================
    // DT
    //=================================================

    float dt =
        (now - lastTime) / 1000.0;

    //=================================================
    // CHECK DT
    //=================================================

    if (dt <= 0.0)
        return;

    //=================================================
    // ENCODER DIFFERENCE
    //=================================================

    int32_t deltaLeft =
        odom.encoderLeft -
        lastEncoderLeft;

    int32_t deltaRight =
        odom.encoderRight -
        lastEncoderRight;

    //=================================================
    // ENCODER -> DISTANCE
    //
    // distance = pulses / PPR * circumference
    //=================================================

    float distanceLeft =
        ((float)deltaLeft / PPR)
        * WHEEL_CIRCUMFERENCE;

    float distanceRight =
        ((float)deltaRight / PPR)
        * WHEEL_CIRCUMFERENCE;

    //=================================================
    // DISTANCE -> VELOCITY
    //=================================================

    vLeft =
        distanceLeft / dt;

    vRight =
        distanceRight / dt;

    //=================================================
    // ROBOT LINEAR VELOCITY
    //=================================================

    linearVelocity =
        (vLeft + vRight) / 2.0;

    //=================================================
    // ROBOT ANGULAR VELOCITY
    //
    // omega = (Vr - Vl) / wheel_base
    //=================================================

    angularVelocity =
        (vRight - vLeft) /
        WHEEL_BASE;

    //=================================================
    // UPDATE
    //=================================================

    lastEncoderLeft =
        odom.encoderLeft;

    lastEncoderRight =
        odom.encoderRight;

    lastTime = now;
}

//=====================================================
// SETUP
//=====================================================

void setup()
{
    Serial.begin(115200);

    //=================================================
    // INITIALIZE
    //=================================================

    memset(&odom, 0, sizeof(odom));

    memset(&control, 0, sizeof(control));

    control.state = STOP;

    lastTime = 0;

    //=================================================
    // WIFI
    //=================================================

    WiFi.mode(WIFI_STA);

    Serial.println();
    Serial.println("==============================");
    Serial.print("Controller MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.println("==============================");

    //=================================================
    // ESP-NOW
    //=================================================

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("ESP-NOW Init Failed");

        return;
    }

    //=================================================
    // CALLBACK
    //=================================================

    esp_now_register_send_cb(
        OnDataSent
    );

    esp_now_register_recv_cb(
        OnDataRecv
    );

    //=================================================
    // ADD GATEWAY PEER
    //=================================================

    esp_now_peer_info_t peerInfo = {};

    memcpy(
        peerInfo.peer_addr,
        receiverMAC,
        6
    );

    peerInfo.channel = 0;

    peerInfo.encrypt = false;

    if (!esp_now_is_peer_exist(receiverMAC))
    {
        if (
            esp_now_add_peer(&peerInfo)
            != ESP_OK
        )
        {
            Serial.println(
                "Add Peer Failed"
            );

            return;
        }
    }

    Serial.println("Peer OK");

    //=================================================
    // READY
    //=================================================

    Serial.println(
        "Controller Ready"
    );

    Serial.println(
        "Commands:"
    );

    Serial.println(
        "W = Forward"
    );

    Serial.println(
        "A = Left"
    );

    Serial.println(
        "D = Right"
    );

    Serial.println(
        "S = Stop"
    );

    Serial.println(
        "X = Backward"
    );
}

//=====================================================
// LOOP
//=====================================================

void loop()
{
    //=================================================
    // READ COMMAND FROM SERIAL
    //=================================================

    while (Serial.available())
    {
        char cmd = Serial.read();

        //=================================================
        // PROCESS COMMAND
        //=================================================

        if (controlRobot(cmd))
        {
            //=============================================
            // SEND CONTROL TO ROBOT
            //=============================================

            esp_err_t result =
                esp_now_send(
                    receiverMAC,
                    (uint8_t *)&control,
                    sizeof(ControlData)
                );

            //=============================================
            // CHECK
            //=============================================

            if (result != ESP_OK)
            {
                Serial.print(
                    "ESP-NOW Error: "
                );

                Serial.println(result);
            }
        }
    }
}

//=====================================================
// ROBOT CONTROL
//=====================================================

bool controlRobot(char cmd)
{
    switch (cmd)
    {
        //=================================================
        // FORWARD
        //=================================================

        case 'w':
        case 'W':

            control.state =
                GO_FORWARD;

            return true;

        //=================================================
        // LEFT
        //=================================================

        case 'a':
        case 'A':

            control.state =
                TURN_LEFT;

            return true;

        //=================================================
        // RIGHT
        //=================================================

        case 'd':
        case 'D':

            control.state =
                TURN_RIGHT;

            return true;

        //=================================================
        // STOP
        //=================================================

        case 's':
        case 'S':

            control.state =
                STOP;

            return true;

        //=================================================
        // BACKWARD
        //=================================================

        case 'x':
        case 'X':

            control.state =
                BACKWARD;

            return true;

        //=================================================
        // INVALID
        //=================================================

        default:

            return false;
    }
}