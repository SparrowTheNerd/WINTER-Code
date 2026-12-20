#pragma once

#include <stm32h7xx_hal.h>
#include <fatfs.h>
#include "abstract.h"
#include <string.h>
#include <stdio.h>
#include <spi.h>

struct packet {
    // uint8_t startByte = 0xFC;
    float time; // millisecond runtime
    uint32_t time_unix; // GPS UTC time
    uint8_t state; // state machine state
    float ekfState[10]; // inertial state vector (quaternion, position, velocity)
    float errState[18]; // error state vector (angle error, velocity error, position error, gyro bias, accel bias, mag bias)
    float pDiag[9]; // diagonal of P matrix not including sensor biases
    float accel[3]; // accelerometer 
    float highG[3]; // high-G accelerometer
    float gyro[3]; // gyroscope
    float mag[3]; // magnetometer
    int32_t lat; // GPS latitude
    int32_t lon; // GPS longitude
    int32_t gpsAlt; // GPS altitude
    int32_t gpsNVel; // GPS north velocity
    int32_t gpsEVel; // GPS east velocity
    int32_t gpsHeading; // GPS heading

    uint8_t numsats; // number of satellites used in fix
    float baroAlt; // barometer altitude
    float baroTemp; // barometer temperature
    uint8_t voltage; // battery voltage in decivolts
    uint8_t pyros[6]; // pyro channels
    uint8_t servos[4]; // servo PWM values
    float climbRate; // state machine climb rate estimate (m/s, positive up)
    uint8_t flags; // bit0: high-G accel in use, bit1: apogee detected (EKF off), bit2: climb rate from GPS (else baro)
    uint8_t pad[2] = {0xFF, 0xFF}; // padding to make 256 bytes
} __attribute__((packed));

static_assert(sizeof(packet) == 256, "log packet must stay 256 bytes");

#define PACKET_FLAG_HIGHG   (1U << 0)
#define PACKET_FLAG_APOGEE  (1U << 1)
#define PACKET_FLAG_GPSRATE (1U << 2)

extern packet dataPacket;

typedef enum { // SD card state machine states
    SD_IDLE = 0,
    SD_OPEN,
    SD_STREAMING,
    SD_CLOSE
} SD_State_t;

void sdInit();
void logMachine();
void logData();
void SD_Busy_Wait();
void SD_Ready_Callback();
void SD_Ready_Notify();
void writeData();
