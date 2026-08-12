#ifndef MARVELMIND_H
#define MARVELMIND_H

#include <Arduino.h>

class Marvelmind{
    
    public:
        Marvelmind(HardwareSerial &serial);

        void begin(uint32_t baudrate = 115200);

        void update();
        
        bool available();

        float getX();
        float getY();
        float getZ();

        int32_t getXmm();
        int32_t getYmm();
        int32_t getZmm();

        int64_t getTimestamp();
        uint16_t getOrientation();
        uint16_t getTimeShift();
        uint8_t getAddress();
        uint8_t getFlags();
    private: 
        #pragma pack(push, 1)
            struct PositionPacket{
                int64_t timestamp;

                int32_t x;
                int32_t y;
                int32_t z;

                uint8_t flags;
                uint8_t address;

                uint16_t orientation;
                uint16_t timeShift;
            };
        #pragma pack(pop)

            HardwareSerial &_serial;

            PositionPacket _position;

            bool _newData;
            
            void readPacket();
};

#endif