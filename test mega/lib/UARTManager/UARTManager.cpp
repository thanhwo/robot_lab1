#include "UARTManager.h"

#define UART_SEND_INTERVAL 10

UARTManager::UARTManager(
    HardwareSerial &serial,
    uint32_t baudRate
)
    : serial(serial),
      baudRate(baudRate),
      rxIndex(0),
      x(0.0f),
      y(0.0f),
      heading(0.0f),
      uartStarted(false),
      lastCMDReceived(0),
      lastSendTime(0),
      rxCount(0),
      lastFreqTime(0),
      rxFrequency(0.0f)
{
}

void UARTManager::begin()
{
    serial.begin(baudRate);

    lastCMDReceived = millis();
    lastFreqTime = millis();
}

void UARTManager::update()
{
    while (serial.available())
    {
        char c = serial.read();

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

    updateFrequency();
}

void UARTManager::processCommand(char *buffer)
{
    char *p;

    // =========================
    // X
    // =========================

    p = strstr(buffer, "X = ");

    if (p == nullptr)
    {
        return;
    }

    x = atof(p + 4);

    // =========================
    // Y
    // =========================

    p = strstr(buffer, "Y = ");

    if (p == nullptr)
    {
        return;
    }

    y = atof(p + 4);

    // =========================
    // ANGLE
    // =========================

    p = strstr(buffer, "ANGLE = ");

    if (p == nullptr)
    {
        return;
    }

    heading = atof(p + 8);

    // =========================
    // UART OK
    // =========================

    lastCMDReceived = millis();

    uartStarted = true;

    rxCount++;
}

void UARTManager::updateFrequency()
{
    unsigned long now = millis();

    if (now - lastFreqTime >= 1000)
    {
        rxFrequency =
            rxCount * 1000.0f /
            (now - lastFreqTime);

        Serial.print("UART RX Frequency = ");
        Serial.print(rxFrequency, 2);
        Serial.println(" Hz");

        rxCount = 0;
        lastFreqTime = now;
    }
}

float UARTManager::getX() const
{
    return x;
}

float UARTManager::getY() const
{
    return y;
}

float UARTManager::getHeading() const
{
    return heading;
}

float UARTManager::getFrequency() const
{
    return rxFrequency;
}

bool UARTManager::hasStarted() const
{
    return uartStarted;
}

bool UARTManager::isTimeout(unsigned long timeout) const
{
    return millis() - lastCMDReceived > timeout;
}

void UARTManager::send(
    float x,
    float y,
    float heading,
    int marvelID,
    int pwmA,
    int pwmB
)
{
    unsigned long now = millis();

    if (now - lastSendTime < UART_SEND_INTERVAL)
    {
        return;
    }

    lastSendTime = now;

    serial.print("ENC,");

    serial.print(x, 3);
    serial.print(",");

    serial.print(y, 3);
    serial.print(",");

    serial.print(heading, 2);
    serial.print(",");

    serial.print(marvelID);
    serial.print(",");

    serial.print(pwmA);
    serial.print(",");

    serial.println(pwmB);
}