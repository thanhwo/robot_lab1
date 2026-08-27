#ifndef UART_MANAGER_H
#define UART_MANAGER_H

#include <Arduino.h>

class UARTManager
{
public:

    UARTManager(
        HardwareSerial &serial,
        uint32_t baudRate = 115200
    );

    void begin();

    void update();

    void send(
        float x,
        float y,
        float heading,
        int marvelID,
        int pwmA,
        int pwmB
    );

    bool hasStarted() const;

    bool isTimeout(
        unsigned long timeout
    ) const;

    float getX() const;
    float getY() const;
    float getHeading() const;

    float getFrequency() const;

private:

    HardwareSerial &serial;

    uint32_t baudRate;

    static const uint8_t RX_BUFFER_SIZE = 64;

    char rxBuffer[RX_BUFFER_SIZE];
    uint8_t rxIndex;

    float x;
    float y;
    float heading;

    bool uartStarted;

    unsigned long lastCMDReceived;
    unsigned long lastSendTime;

    unsigned long rxCount;
    unsigned long lastFreqTime;

    float rxFrequency;

    void processCommand(char *buffer);
    void updateFrequency();
};

#endif