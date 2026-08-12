#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

// ESP-NOW

uint8_t receiverMAC[] = {0x94, 0xE6, 0x86, 0x3A, 0xC3, 0x88};
// ROBOT STATE

enum RobotState
{
    GO_FORWARD,
    TURN_LEFT,
    TURN_RIGHT,
    STOP,
    BACKWARD
};

RobotState state = STOP;
// PWM
const int MAX_PWM = 255;

int pwmLeft  = 0.30 * MAX_PWM;
int pwmRight = 0.30 * MAX_PWM;
// ESP-NOW DATA
#pragma pack(push, 1)

typedef struct
{
    uint8_t state;
} ControlData;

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

#pragma pack(pop)
// VARIABLES
ControlData control;
OdomData odom;
// UART
HardwareSerial MegaSerial(2);

// ESP32
// RX = GPIO16
// TX = GPIO17
// TIMING
uint32_t lastUARTSend = 0;
uint32_t lastESPNowSend = 0;
uint32_t lastDebug = 0;

const uint32_t UART_SEND_INTERVAL = 10;      // 100 Hz
const uint32_t ESPNOW_INTERVAL     = 20;      // 50 Hz
const uint32_t DEBUG_INTERVAL      = 500;     // 2 Hz

//=====================================================
// UART TIMEOUT
//=====================================================

uint32_t lastMegaData = 0;

const uint32_t MEGA_TIMEOUT = 500;

//=====================================================
// FUNCTION DECLARATION
//=====================================================

void receiveUART();
void sendUART();
void sendESPNow();

void OnDataSent(
    const uint8_t *mac_addr,
    esp_now_send_status_t status
);

void OnDataRecv(
    const uint8_t *mac_addr,
    const uint8_t *incomingData,
    int len
);

//=====================================================
// ESP-NOW SEND CALLBACK
//=====================================================

void OnDataSent(
    const uint8_t *mac_addr,
    esp_now_send_status_t status)
{
    /*
     * Không Serial.print ở đây.
     *
     * Callback ESP-NOW chạy trong context của WiFi task,
     * Serial quá nhiều có thể gây chậm hệ thống.
     */
}

//=====================================================
// ESP-NOW RECEIVE CALLBACK
//=====================================================

void OnDataRecv(
    const uint8_t *mac_addr,
    const uint8_t *incomingData,
    int len)
{
    if (len != sizeof(ControlData))
        return;

    memcpy(
        &control,
        incomingData,
        sizeof(ControlData)
    );

    if (control.state > BACKWARD)
        return;

    state = (RobotState)control.state;
}

//=====================================================
// SETUP
//=====================================================

void setup()
{
    Serial.begin(115200);

    //=================================================
    // INIT ODOM
    //=================================================

    odom.encoderLeft  = 0;
    odom.encoderRight = 0;

    odom.angle = 0.0;

    odom.id = 0;

    odom.x = 0;
    odom.y = 0;
    odom.z = 0;

    //=================================================
    // UART MEGA
    //=================================================

    MegaSerial.begin(
        115200,
        SERIAL_8N1,
        16,     // RX
        17      // TX
    );

    //=================================================
    // WIFI
    //=================================================

    WiFi.mode(WIFI_STA);

    Serial.print("ESP32 MAC: ");
    Serial.println(WiFi.macAddress());

    //=================================================
    // ESP-NOW INIT
    //=================================================

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("ESP-NOW Init Failed");
        return;
    }

    //=================================================
    // CALLBACK
    //=================================================

    esp_now_register_send_cb(OnDataSent);

    esp_now_register_recv_cb(OnDataRecv);

    //=================================================
    // ADD PEER
    //=================================================

    esp_now_peer_info_t peerInfo = {};

    memcpy(
        peerInfo.peer_addr,
        receiverMAC,
        6
    );

    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_is_peer_exist(receiverMAC))
    {
        Serial.println("Peer already exists");
    }
    else
    {
        if (esp_now_add_peer(&peerInfo) != ESP_OK)
        {
            Serial.println("Add Peer Failed");
            return;
        }

        Serial.println("Peer Added");
    }

    //=================================================
    // READY
    //=================================================

    lastMegaData = millis();

    Serial.println("==============================");
    Serial.println("ESP32 READY");
    Serial.println("==============================");
}

//=====================================================
// LOOP
//=====================================================

void loop()
{
    receiveUART();

    sendUART();

    sendESPNow();

    if (millis() - lastMegaData > MEGA_TIMEOUT)
    {
        state = STOP;
    }

    if (millis() - lastDebug >= DEBUG_INTERVAL)
    {
        lastDebug = millis();

        Serial.print("State=");
        Serial.print((int)state);

        Serial.print(" | L=");
        Serial.print(odom.encoderLeft);

        Serial.print(" | R=");
        Serial.print(odom.encoderRight);

        Serial.print(" | Angle=");
        Serial.print(odom.angle);

        Serial.print(" | ID=");
        Serial.print(odom.id);

        Serial.print(" | X=");
        Serial.print(odom.x);

        Serial.print(" | Y=");
        Serial.print(odom.y);

        Serial.print(" | Z=");
        Serial.println(odom.z);
    }
}

void receiveUART()
{
    static char rxBuffer[128];

    static uint8_t index = 0;

    while (MegaSerial.available())
    {
        char c = MegaSerial.read();

        if (c == '\n')
        {
            rxBuffer[index] = '\0';

            long left;
            long right;

            float angle;

            int id;

            long x;
            long y;
            long z;

            int n = sscanf(
                rxBuffer,
                "ENC,%ld,%ld,%f,%d,%ld,%ld,%ld",
                &left,
                &right,
                &angle,
                &id,
                &x,
                &y,
                &z
            );

            if (n == 7)
            {
                if (id >= 0 && id <= 255)
                {
                    odom.encoderLeft = (int32_t)left;
                    odom.encoderRight = (int32_t)right;

                    odom.angle = angle;

                    odom.id = (uint8_t)id;

                    odom.x = (int32_t)x;
                    odom.y = (int32_t)y;
                    odom.z = (int32_t)z;

                    lastMegaData = millis();
                }
            }

            index = 0;
        }

        else if (c == '\r'){}
        else
        {
            if (index < sizeof(rxBuffer) - 1)
            {
                rxBuffer[index++] = c;
            }
            else
            {
                // Buffer overflow
                index = 0;
            }
        }
    }
}

void sendUART()
{
    if (millis() - lastUARTSend < UART_SEND_INTERVAL)
        return;

    lastUARTSend = millis();

    MegaSerial.print("CMD,");
    MegaSerial.print(pwmLeft);
    MegaSerial.print(",");
    MegaSerial.print(pwmRight);
    MegaSerial.print(",");
    MegaSerial.println((int)state);
}


void sendESPNow()
{
    if (millis() - lastESPNowSend < ESPNOW_INTERVAL)
        return;

    lastESPNowSend = millis();

    esp_err_t result = esp_now_send(
        receiverMAC,
        (uint8_t *)&odom,
        sizeof(OdomData)
    );

    if (result != ESP_OK)
    {
        Serial.print("ESP-NOW Error = ");
        Serial.println(result);
    }
}