#include "Marvelmind.h"

Marvelmind::Marvelmind(HardwareSerial &serial) : _serial(serial) {
    _newData = false;
}

void Marvelmind::begin(uint32_t baudrate) {
    _serial.begin(baudrate);
}

void Marvelmind::update() {
    _newData = false;

    if (_serial.available() < 2) return;
    if (_serial.read() != 0xFF) return;
    if (_serial.read() != 0x47) return;

    while(_serial.available() < 3);

    uint16_t id = _serial.read();
    id |= ((uint16_t)_serial.read() << 8);

    uint8_t size = _serial.read();

    if (id != 0x0081) return; 

    if (size != sizeof(PositionPacket)) return;

    while (_serial.available() < size +2);

    _serial.readBytes((char *)&_position, sizeof(_position));

    _serial.read();
    _serial.read();

    if(!(_position.flags & 0x01)) {
        _newData = true;
    }
}

bool Marvelmind::available() {
    return _newData;
}

float Marvelmind::getX(){ return _position.x / 1000.0f; }
float Marvelmind::getY(){ return _position.y / 1000.0f; }
float Marvelmind::getZ(){ return _position.z / 1000.0f; }

int32_t Marvelmind::getXmm() { return _position.x; }
int32_t Marvelmind::getYmm() { return _position.y; }
int32_t Marvelmind::getZmm() { return _position.z; }

uint8_t Marvelmind::getAddress() { return _position.address; }
uint8_t Marvelmind::getFlags() { return _position.flags; }

int64_t Marvelmind::getTimestamp() { return _position.timestamp; }
uint16_t Marvelmind::getOrientation() { return _position.orientation; }
uint16_t Marvelmind::getTimeShift() { return _position.timeShift; }