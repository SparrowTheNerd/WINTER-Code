#pragma once

#include "stm32h7xx_hal.h"
#include "SX1262_Definitions.h"

/*
 * SX1262 LoRa transceiver driver (C++ port of the original C driver by Saba_Abiri).
 *
 * Pins come from main.h: LoRa_CS, LoRa_RST, LoRa_BUSY and LoRa_PA_EN (external 0.5 W PA).
 * Interrupt status is polled over SPI; DIO1 is left unmapped because PB12 (LoRa_INT) is
 * currently configured as an MCU output in CubeMX.
 *
 * Transmit() is non-blocking: it starts the packet and returns. Call TxBusy() each loop
 * until it returns false; that also turns the PA off once the packet has gone out.
 */
class SX1262 {
    public:
        SX1262(SPI_HandleTypeDef *hspi, uint32_t freq,
               uint8_t sf = 7, uint8_t bw = SX1262_LORA_BW_250_0, uint8_t cr = SX1262_LORA_CR_4_5,
               int8_t txPower = 0, uint16_t preambleLen = 12, bool crc = false);

        void SetTcxo(uint8_t voltage, uint32_t delayUs); // call before Init(); voltage: SX1262_DIO3_OUTPUT_*, delayUs: TCXO startup time
        HAL_StatusTypeDef Init(bool recalibrate = true); // recalibrate: full + image calibration after the TCXO is enabled
                                                         // returns HAL_ERROR if the TCXO fails to start or calibration fails (see GetDeviceErrors())

        // configuration (Init() applies the constructor values)
        HAL_StatusTypeDef SetFrequency(uint32_t frequency);
        HAL_StatusTypeDef SetModulation(uint8_t sf, uint8_t bw, uint8_t cr);
        HAL_StatusTypeDef SetTxPower(int8_t dBm);

        // transmit
        HAL_StatusTypeDef Transmit(const uint8_t *data, uint8_t len); // start a packet; HAL_BUSY if one is still going out
        bool TxBusy();                                                // poll; false once the packet is sent (or timed out)
        HAL_StatusTypeDef TransmitBlocking(const uint8_t *data, uint8_t len);
        uint32_t TimeOnAirMs(uint8_t len) const;                      // airtime of a packet with this payload length

        // receive
        HAL_StatusTypeDef StartReceive();                             // continuous receive
        int16_t ReadPacket(uint8_t *buf, uint8_t maxLen);             // -1: nothing yet, -2: CRC/header error, else payload length

        HAL_StatusTypeDef SetStandby(uint8_t mode = SX1262_STANDBY_XOSC);
        uint8_t GetStatus();                                          // raw status byte: chip mode bits [6:4], command status bits [3:1]
        uint16_t GetIrqStatus();                                      // SX1262_IRQ_* flags
        uint16_t GetDeviceErrors();                                   // OpError flags (datasheet 13.6.1): calibration, XOSC start, PLL lock, PA ramp
        HAL_StatusTypeDef ClearDeviceErrors();

        int8_t lastRssi = 0;   // dBm, last received packet
        int8_t lastSnr = 0;    // dB, last received packet
        bool txTimedOut = false; // the last packet did not report TxDone in time
        // Diagnostics for the last packet: the first IRQ read during TX that had any bit other than TxDone set
        uint16_t txOddIrq = 0;      // that IRQ value (0 = none seen)
        uint8_t  txOddStatus = 0;   // status byte returned with it
        uint32_t txOddTimeMs = 0;   // ms after Transmit() it was read
        uint32_t txOddCount = 0;    // how many such reads in total
        uint8_t  lastStatus = 0;    // status byte from the most recent ReadCommand()

    private:
        HAL_StatusTypeDef WaitBusy(uint32_t timeout = 0); // 0: 10 ms plus the TCXO startup delay
        HAL_StatusTypeDef WriteCommand(uint8_t opcode, const uint8_t *params, uint8_t len);
        HAL_StatusTypeDef ReadCommand(uint8_t opcode, uint8_t *data, uint8_t len); // data receives the bytes after the status byte
        HAL_StatusTypeDef WriteRegister(uint16_t addr, const uint8_t *data, uint8_t len);
        HAL_StatusTypeDef ReadRegister(uint16_t addr, uint8_t *data, uint8_t len);
        HAL_StatusTypeDef WriteBuffer(uint8_t offset, const uint8_t *data, uint8_t len);
        HAL_StatusTypeDef ReadBuffer(uint8_t offset, uint8_t *data, uint8_t len);
        HAL_StatusTypeDef SetPacketParams(uint8_t payloadLen);
        HAL_StatusTypeDef CalibrateImage(uint32_t frequency);
        HAL_StatusTypeDef ClearIrq(uint16_t mask = SX1262_IRQ_ALL);
        HAL_StatusTypeDef Reset();
        static uint32_t BandwidthHz(uint8_t bw);

        SPI_HandleTypeDef *hspi;
        uint32_t freq;
        uint8_t sf;
        uint8_t bw;
        uint8_t cr;
        int8_t txPower;
        uint16_t preambleLen;
        bool crc;
        // ATX-11 TCXO runs from 1.68-3.63 V; DIO3 must stay >= 200 mV below the SX1262's 3.3 V supply, so 3.0 V.
        // 5 ms startup verified on hardware.
        uint8_t tcxoVoltage = SX1262_DIO3_OUTPUT_3_0;
        uint32_t tcxoDelayUs = 5000;

        bool txActive = false;
        uint32_t txStart = 0;
        uint32_t txTimeout = 0;
};
