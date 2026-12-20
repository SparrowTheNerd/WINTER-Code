#include "cpp_main.h"
#include "main.h"
#include "adc.h"
#include "cordic.h"
#include "fmac.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdio.h>

#include "abstract.h"

#include "MMC5983.h"
#include "ICM42688.h"
#include "MS5607.h"
#include "ADXL375.h"
#include "SparkFun_u-blox_GNSS_v3.h"
#include "SX1262.h"

#include "sdDMA.h"

#include "kalman.h"
#include "FlightState.h"
#include "AxisMapping.h"

#include <Eigen/Dense>
using namespace Eigen;

#define CYCLE_TIME 10000 // 10.000 ms of cycles



uint8_t usbTxBuf[USBBUF_MAXLEN];
uint16_t usbTxBufLen;

MMC5983 mag(&hi2c3, MMC5983::_400Hz, MMC5983::_200hz, MMC5983::_75);
ICM42688 imu(&hi2c3, (double[3]){-0.007883,-0.034859,0.199367}, (double[3]){-0.87637251,0.28225871,0.11080921}, ICM42688::_1000dps, ICM42688::_1kHz, ICM42688::_16g, ICM42688::_1kHz);
MS5607 baro(&hi2c3, 0);
ADXL375 highG(&hi2c3, 0b1100, (int8_t[3]){0,0,0});
SFE_UBLOX_GNSS myGNSS;

KalmanFilter ekf;
FlightStateMachine flight;

Vector3d dllh2denu2(Vector3d llh0, Vector3d llh);

uint16_t bufLen = 0;

void print_matrix(Eigen::MatrixXd X);

double prevTime;
double dt;

float lipoVoltage = 0.0f;
float voltsPerBit = 3.3f / 65535.f;

int cpp_main()
{   	
    HAL_ADC_Start(&hadc1);
    while (myGNSS.begin(hi2c3)==false) {
        SerialPrintln((uint8_t*)"GNSS I2C connection failed, retrying...");
        HAL_Delay(1000);
    }

    myGNSS.setI2COutput(COM_TYPE_UBX); // Set the I2C port to output UBX only (turn off NMEA noise)
  
    myGNSS.setNavigationFrequency(10); // Solution rate in Hz (1-40Hz)
    myGNSS.setNavigationRate(1); // How many solutions to produce a measurement (1-127)
    
    myGNSS.setAutoPVT(true); // Tell the GNSS to output each solution periodically
    myGNSS.setDynamicModel(DYN_MODEL_AIRBORNE4g); // Set the dynamic model to airborne 4G

    HAL_Delay(50);

    while(imu.Init() != HAL_OK) {
        SerialPrintln((uint8_t*)"IMU Init Failed"); HAL_Delay(1000);
    }
    while(mag.Init() != HAL_OK) {
        SerialPrintln((uint8_t*)"Mag Init Failed"); HAL_Delay(1000);
    }
    while(highG.Init() != HAL_OK) {
        SerialPrintln((uint8_t*)"High-G Accel Init Failed"); HAL_Delay(1000);
    }
    while(baro.Init() != HAL_OK) {
        SerialPrintln((uint8_t*)"Barometer Init Failed"); HAL_Delay(1000);
    }
    HAL_Delay(2000);

    // Enable DWT Cycle Counter
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55; 
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;


    uint32_t curr = DWT->CYCCNT; // Get current cycle count
    double t = 0;
    uint32_t cycles = (HAL_RCC_GetHCLKFreq() / 1000000) * CYCLE_TIME; // set loop time in cycles
    
    uint8_t startupSIV = myGNSS.getSIV();
    while(startupSIV < 4 || startupSIV == 28 || startupSIV == 92 || startupSIV == 127) {
        sprintf((char*)usbTxBuf, "Waiting for fix... Sats: %d", startupSIV);
        SerialPrintln(usbTxBuf);
        startupSIV = myGNSS.getSIV();
        HAL_Delay(1000);
    }
    sprintf((char*)usbTxBuf, "GNSS Fix Acquired: %d Sats", myGNSS.getSIV());
    SerialPrintln(usbTxBuf);


    sdInit();

    ekf.init(&mag, &imu, &baro, &highG, &myGNSS);
    myGNSS.getPVT();
    flight.init(baro.alt, (double)myGNSS.packetUBXNAVPVT->data.hMSL/1000.0, myGNSS.packetUBXNAVPVT->data.flags.bits.gnssFixOK);
    prevTime = (double)(HAL_GetTick())/1000.0;
    double lastLogTime = -1.0e9;
    FlightInputs fin;

    SerialPrintln((uint8_t*)"Starting main loop...");

    while(1) {

        if(DWT->CYCCNT - curr >= cycles) {
            dt = (double)(DWT->CYCCNT - curr) / (double)HAL_RCC_GetHCLKFreq(); // Calculate elapsed time in s
            curr = DWT->CYCCNT; // Set current time
            t += dt;
            lipoVoltage = (float)analogReadSE(ADC_CHANNEL_10)*voltsPerBit*2.f; 

            // --- read sensors ---
            imu.ReadIMU();
            highG.ReadAccel();
            mag.ReadMag(); // magnetometer is logged only, not fused in the EKF
            baro.GetData();
            bool baroNew = baro.available;
            if(baroNew) {
                baro.Convert();
            }
            bool gpsNew = myGNSS.getPVT();

            // --- navigation: EKF runs until apogee, then the state machine tracks altitude from GPS / baro ---
            if(flight.ekfEnabled()) {
                ekf.predict(dt);
                ekf.update(baroNew, gpsNew);
            }

            bool highGActive;
            fin.t = t;
            fin.accel = SelectBodyAccel(imu.accel_ms2, highG.accel_ms2, &highGActive);
            fin.baroNew = baroNew;
            fin.baroAlt = baro.alt;
            fin.gpsNew = gpsNew;
            fin.gpsFixOK = myGNSS.packetUBXNAVPVT->data.flags.bits.gnssFixOK;
            fin.gpsAlt = (double)myGNSS.packetUBXNAVPVT->data.hMSL/1000.0;
            fin.gpsClimbRate = -(double)myGNSS.packetUBXNAVPVT->data.velD/1000.0;
            fin.gpsSpeedAcc = (double)myGNSS.packetUBXNAVPVT->data.sAcc/1000.0;
            flight.update(fin);

            if(gpsNew) {
                myGNSS.packetUBXNAVPVT->moduleQueried.moduleQueried1.bits.all = false; // flag GNSS data as consumed
            }

            // --- logging: every cycle until apogee, then at the descent rate ---
            if(t - lastLogTime < flight.logInterval()) {
                continue;
            }
            lastLogTime = t;

            // dataPacket.startByte = 0xFC;
            dataPacket.time = (float)t;
            dataPacket.state = flight.state;
            dataPacket.climbRate = (float)flight.climbRate;
            dataPacket.flags = (highGActive ? PACKET_FLAG_HIGHG : 0)
                             | (flight.apogeeDetected ? PACKET_FLAG_APOGEE : 0)
                             | (flight.gpsUsed ? PACKET_FLAG_GPSRATE : 0);
            dataPacket.time_unix = 0.0f;
            for(int j = 0; j < 3; j++) {
                dataPacket.accel[j] = (float)imu.accel_ms2[j];
                dataPacket.gyro[j] = (float)imu.gyro_dps[j];
                dataPacket.mag[j] = (float)mag.mag_gauss[j];
                dataPacket.highG[j] = (float)highG.accel_ms2[j];
            }

            
            dataPacket.lat = myGNSS.packetUBXNAVPVT->data.lat;
            dataPacket.lon = myGNSS.packetUBXNAVPVT->data.lon;
            dataPacket.gpsAlt = myGNSS.packetUBXNAVPVT->data.height;
            dataPacket.gpsNVel = myGNSS.packetUBXNAVPVT->data.velN;
            dataPacket.gpsEVel = myGNSS.packetUBXNAVPVT->data.velE;
            dataPacket.gpsHeading = myGNSS.packetUBXNAVPVT->data.headMot;
            dataPacket.numsats = myGNSS.packetUBXNAVPVT->data.numSV;
            dataPacket.baroAlt = (float)baro.alt;
            dataPacket.baroTemp = (float)baro.temp;
            dataPacket.voltage = (uint8_t)(lipoVoltage*10); // Convert voltage to decivolts for storage
            // dataPacket.crcpad = 0xFFFF; 
            memcpy(dataPacket.ekfState, (ekf.intState.cast<float>().eval()).data(), 40);
            memcpy(dataPacket.errState, (ekf.errState.cast<float>().eval()).data(), 72);
            memcpy(dataPacket.pDiag, (ekf.P.diagonal().cast<float>().eval()).data(), 36);
            // logMachine();
            writeData();
            // printCounter++;
            
            // if(printCounter > 20) {
            //     print_matrix(ekf.intState.transpose());
            //     // HAL_Delay(2);
            //     // print_matrix(ekf.errState.transpose());
            //     // sprintf((char*)usbTxBuf,"Pressure: %d Pa",baro.pres);
            //     // SerialPrintln(usbTxBuf);

                // HAL_Delay(1);
                // sprintf((char*)usbTxBuf, "%.5f \t %.5f \t %.5f    ",imu.accel_ms2[0], imu.accel_ms2[1], imu.accel_ms2[2]);
                // bufLen = sprintf((char*)usbTxBuf, ">3D|Orientation:S:cube:P:0:0:0:Q:%.5f:%.5f:%.5f:%.5f:W:1:H:1:D:1:C:#ff0000\r\n", -ekf.intState(1), ekf.intState(3), ekf.intState(2), ekf.intState(0));
                // bufLen += sprintf((char*)usbTxBuf+bufLen, ">aX: %.5f\r\n>aY: %.5f\r\n>aZ: %.5f\r\n", imu.accel_ms2[0], imu.accel_ms2[1], imu.accel_ms2[2]);
                // bufLen += sprintf((char*)usbTxBuf+bufLen, ">gX: %.5f\r\n>gY: %.5f\r\n>gZ: %.5f", imu.gyro_dps[0], imu.gyro_dps[1], imu.gyro_dps[2]);
                // SerialPrintln(usbTxBuf);
                // printCounter = 0;
            // } 
        }
    }

}

void print_matrix(Eigen::MatrixXd X)  
{
    uint16_t bufLen = 0;

    uint8_t nrow = X.rows();
    uint8_t ncol = X.cols();
    for (uint8_t i=0; i<nrow; i++) {   
        bufLen+=sprintf((char*)usbTxBuf+bufLen, "[");

        for (uint8_t j=0; j<ncol; j++) {
            bufLen+=sprintf((char*)usbTxBuf+bufLen, "%.5f", X(i,j));

            if(j<ncol-1) bufLen+=sprintf((char*)usbTxBuf+bufLen, ",");
        }
        bufLen+=sprintf((char*)usbTxBuf+bufLen, "]\n");
    }
    SerialPrintln(usbTxBuf);
}

