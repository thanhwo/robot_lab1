#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <Wire.h>
#include "Config.h" 
#include "sonar.h"
#include "Motor.h"
#include "Encoder.h"
#include <Wire.h>
#include <QMC5883LCompass.h>
#include "GY271.h"
#include "Marvelmind.h"
#include "RobotTypes.h"
#include "Navigation.h"
#include "UARTManager.h"

//---------- DINH NGHIA CAC CHAN ------------//
// --- CẤU HÌNH CHÂN ĐỘNG CƠ A (Bánh TRÁI) ---
const int ENA = 9, IN1 = 8, IN2 = 7;
const int ENC_Left_C1 = 2; // Chân ngắt INT0
const int ENC_Left_C2 = 3; 
volatile long Left_Pos = 0;

// --- CẤU HÌNH CHÂN ĐỘNG CƠ B (Bánh PHẢI) ---
const int ENB = 10, IN3 = 6, IN4 = 5;
const int ENC_Right_C1 = 18; // Chân ngắt INT5 trên Arduino Mega
const int ENC_Right_C2 = 19;
volatile long Right_Pos = 0;

// --- CAU HINH 5 SONAR ---
const int trigPinRight = 22, echoPinRight = 23; // Sonar 1 (Trước-Phải) - *Ghi chú: Theo tên biến của bạn
const int trigPinDiaR  = 24, echoPinDiaR  = 25; // Sonar 2 (Chéo-Phải)
const int trigPinMid   = 26, echoPinMid   = 27; // Sonar 3 (Trục GIỮA PHÍA TRƯỚC)
const int trigPinDiaL  = 28, echoPinDiaL  = 29; // Sonar 4 (Chéo-Trái)
const int trigPinLeft  = 30, echoPinLeft  = 31; // Sonar 5 (Bên Trái)
//-----------------------------------------------------//
// Khai báo MARVELMIND
Marvelmind marvelmind(Serial3);
uint8_t marvelID = 0;
float marvelX = 0;
float marvelY = 0;
float marvelZ = 0;

// UART SETUP 
#define UART_SEND_INTERVAL 10 
#define UART_TIMEOUT 500
#define RX_BUFFER_SIZE 64

extern unsigned long lastUARTSend;
extern unsigned long lastCMDReceived;

extern char rxBuffer[RX_BUFFER_SIZE];
extern uint8_t rxIndex;
//------------------------------------
QMC5883LCompass compass;

bool initialized = false;


// --- Robot Config Variables ---
const float PPR = 374.0;
const float pi = 3.1415926;
const float WHEEL_DIAMETER = 6.5;
float circumference = pi * WHEEL_DIAMETER;     // cm
const float TrucBanh = 17.5;          // cm (Khoảng cách giữa 2 tâm bánh xe)
int pwmA;
int pwmB;
bool finish = false;

const int SAFE_DISTANCE = 30;

float x, y;
float filteredAngle = 0.0;

float x1;
float y1;
float heading1;

const int MIN_PWM = 60;
const int MAX_PWM = 180;
#define AVOID_PWM 80

float dt;
const float KP_HEADING = 15.0f;
const float KI_HEADING = 0.001f;
const float KD_HEADING = 0.01f;
#define GOAL_TOLERANCE 0.1f

#endif
