#include "SX1262.h"
#include "main.h"
#include <string.h>
#include <math.h>

#define CS_LOW()  HAL_GPIO_WritePin(LoRa_CS_GPIO_Port, LoRa_CS_Pin, GPIO_PIN_RESET)
#define CS_HIGH() HAL_GPIO_WritePin(LoRa_CS_GPIO_Port, LoRa_CS_Pin, GPIO_PIN_SET)
#define PA_ON()   HAL_GPIO_WritePin(LoRa_PA_EN_GPIO_Port, LoRa_PA_EN_Pin, GPIO_PIN_SET)
#define PA_OFF()  HAL_GPIO_WritePin(LoRa_PA_EN_GPIO_Port, LoRa_PA_EN_Pin, GPIO_PIN_RESET)

#define RETURN_IF_ERROR(x) do { HAL_StatusTypeDef st_ = (x); if (st_ != HAL_OK) return st_; } while (0)

static constexpr uint32_t SPI_TIMEOUT = 10;  // ms
static constexpr uint8_t NOP = 0x00;
static constexpr uint16_t IRQ_MASK = SX1262_IRQ_TX_DONE | SX1262_IRQ_RX_DONE | SX1262_IRQ_TIMEOUT
                                   | SX1262_IRQ_CRC_ERR | SX1262_IRQ_HEADER_ERR;
static constexpr uint8_t LORA_SYNC_WORD_MSB_RESET = 0x14; // reset value of register 0x0740, used as a comms check
static constexpr uint16_t ERR_XOSC_AND_CALIB = 0x003F;    // OpError bits 0-4 (calibration) and 5 (XOSC start)
static constexpr uint8_t MODE_STBY_XOSC = 0x3;            // GetStatus chip mode

/**
 * @param  hspi: SPI handle (LoRa_SPI_HANDLE)
 * @param  freq: carrier frequency in Hz
 * @param  sf: spreading factor 5-12
 * @param  bw: bandwidth code, SX1262_LORA_BW_*
 * @param  cr: coding rate code, SX1262_LORA_CR_* (1-4 -> 4/5-4/8)
 * @param  txPower: SX1262 output power in dBm (-9 to 22), before the external PA
 * @param  preambleLen: preamble length in symbols
 * @param  crc: append a payload CRC (the receiver must match)
 */
SX1262::SX1262(SPI_HandleTypeDef *hspi, uint32_t freq, uint8_t sf, uint8_t bw, uint8_t cr,
               int8_t txPower, uint16_t preambleLen, bool crc) {
    this->hspi = hspi;
    this->freq = freq;
    this->sf = sf;
    this->bw = bw;
    this->cr = cr;
    this->txPower = txPower;
    this->preambleLen = preambleLen;
    this->crc = crc;
}

/**
 * @brief  TCXO supply voltage and startup time; call before Init()
 * @param  voltage: SX1262_DIO3_OUTPUT_* (must be at least 200 mV below the SX1262 supply)
 * @param  delayUs: time the radio waits for the TCXO to start before using it
 */
void SX1262::SetTcxo(uint8_t voltage, uint32_t delayUs) {
    tcxoVoltage = voltage;
    tcxoDelayUs = delayUs;
}

/**
 * @brief  Reset and configure the radio for LoRa; leaves it in STDBY_XOSC
 * @retval HAL_ERROR if the radio does not respond correctly, the TCXO does not start or calibration fails
 */
HAL_StatusTypeDef SX1262::Init(bool recalibrate) {
    PA_OFF();
    txActive = false;
    RETURN_IF_ERROR(Reset());
    RETURN_IF_ERROR(SetStandby(SX1262_STANDBY_RC));

    // DIO3 powers the TCXO; the delay is in 15.625 us steps
    const uint32_t delaySteps = (tcxoDelayUs * 64UL) / 1000UL;
    const uint8_t tcxo[4] = {tcxoVoltage, (uint8_t)(delaySteps >> 16), (uint8_t)(delaySteps >> 8), (uint8_t)delaySteps};
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_DIO3_AS_TCXO_CTRL, tcxo, 4));
    RETURN_IF_ERROR(ClearDeviceErrors()); // XOSC_START_ERR is always set at reset when a TCXO is used

    // the power-on calibration ran before the TCXO was enabled, so recalibrate everything
    if (recalibrate) {
        const uint8_t cal = SX1262_CALIBRATE_ALL;
        RETURN_IF_ERROR(WriteCommand(SX1262_CMD_CALIBRATE, &cal, 1));
        RETURN_IF_ERROR(WaitBusy(50 + tcxoDelayUs / 1000));
        if (GetDeviceErrors() & ERR_XOSC_AND_CALIB) {
            return HAL_ERROR;
        }
    }

    // comms check
    uint8_t reg = 0;
    RETURN_IF_ERROR(ReadRegister(SX1262_REG_LORA_SYNC_WORD_MSB, &reg, 1));
    if (reg != LORA_SYNC_WORD_MSB_RESET) {
        return HAL_ERROR;
    }

    const uint8_t rfSwitch = 0x01; // DIO2 drives the RF switch
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_DIO2_AS_RF_SWITCH_CTRL, &rfSwitch, 1));

    const uint8_t packetType = SX1262_PACKET_TYPE_LORA;
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_PACKET_TYPE, &packetType, 1));

    if (recalibrate) {
        RETURN_IF_ERROR(CalibrateImage(freq));
    }
    RETURN_IF_ERROR(SetFrequency(freq));

    const uint8_t stopOnPreamble = 0x00; // Rx timeout stops on sync word / header detection
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_STOP_TIMER_ON_PREAMBLE, &stopOnPreamble, 1));

    RETURN_IF_ERROR(SetModulation(sf, bw, cr));

    // PA config: low drive into the external 0.5 W PA (paDutyCycle 1, hpMax 0, SX1262, paLut 1)
    const uint8_t paConfig[4] = {0x01, 0x00, 0x00, 0x01};
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_PA_CONFIG, paConfig, 4));
    RETURN_IF_ERROR(SetTxPower(txPower));

    const uint8_t symbTimeout = 0x00;
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_LORA_SYMB_NUM_TIMEOUT, &symbTimeout, 1));

    // enable the IRQs we poll for; none are routed to DIO pins
    const uint8_t irqParams[8] = {(uint8_t)(IRQ_MASK >> 8), (uint8_t)IRQ_MASK, 0, 0, 0, 0, 0, 0};
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_DIO_IRQ_PARAMS, irqParams, 8));

    const uint8_t fallback = SX1262_RX_TX_FALLBACK_MODE_STDBY_XOSC;
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_RX_TX_FALLBACK_MODE, &fallback, 1));

    const uint8_t baseAddr[2] = {0x00, 0x00}; // Tx and Rx both use the whole 256-byte buffer
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_BUFFER_BASE_ADDRESS, baseAddr, 2));

    RETURN_IF_ERROR(ClearIrq());

    // switching to STDBY_XOSC proves the TCXO starts within the configured delay
    RETURN_IF_ERROR(SetStandby(SX1262_STANDBY_XOSC));
    if (((GetStatus() >> 4) & 0x7) != MODE_STBY_XOSC || (GetDeviceErrors() & ERR_XOSC_AND_CALIB)) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

/*
 * CONFIGURATION
 */

/**
 * @brief  Set the carrier frequency
 * @param  frequency: Hz
 */
HAL_StatusTypeDef SX1262::SetFrequency(uint32_t frequency) {
    const uint32_t rf = (uint32_t)(((uint64_t)frequency << 25) / 32000000ULL); // frequency / (32 MHz / 2^25)
    const uint8_t params[4] = {(uint8_t)(rf >> 24), (uint8_t)(rf >> 16), (uint8_t)(rf >> 8), (uint8_t)rf};
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_RF_FREQUENCY, params, 4));
    freq = frequency;
    return HAL_OK;
}

/**
 * @brief  Set LoRa modulation; low data rate optimisation is enabled automatically when required
 * @param  sf: spreading factor 5-12
 * @param  bw: SX1262_LORA_BW_*
 * @param  cr: SX1262_LORA_CR_*
 */
HAL_StatusTypeDef SX1262::SetModulation(uint8_t sf, uint8_t bw, uint8_t cr) {
    const double symbolMs = 1000.0 * (double)(1UL << sf) / (double)BandwidthHz(bw);
    const uint8_t ldro = (symbolMs >= 16.38) ? 0x01 : 0x00; // datasheet: required for symbol times >= 16.38 ms
    const uint8_t params[4] = {sf, bw, cr, ldro};
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_MODULATION_PARAMS, params, 4));
    this->sf = sf;
    this->bw = bw;
    this->cr = cr;
    return HAL_OK;
}

/**
 * @brief  Set the SX1262 output power (into the external PA)
 * @param  dBm: -9 to 22
 */
HAL_StatusTypeDef SX1262::SetTxPower(int8_t dBm) {
    if (dBm < -9) dBm = -9;
    if (dBm > 22) dBm = 22;
    const uint8_t params[2] = {(uint8_t)dBm, SX1262_PA_RAMP_40U};
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_SET_TX_PARAMS, params, 2));
    txPower = dBm;
    return HAL_OK;
}

/*
 * TRANSMIT
 */

/**
 * @brief  Start transmitting a packet and return immediately; poll TxBusy() until it returns false
 * @param  data: payload
 * @param  len: payload length (1-255)
 * @retval HAL_BUSY if the previous packet is still being sent
 */
HAL_StatusTypeDef SX1262::Transmit(const uint8_t *data, uint8_t len) {
    if (txActive) {
        return HAL_BUSY;
    }
    RETURN_IF_ERROR(SetStandby(SX1262_STANDBY_XOSC));
    RETURN_IF_ERROR(SetPacketParams(len));
    RETURN_IF_ERROR(WriteBuffer(0x00, data, len));
    RETURN_IF_ERROR(ClearIrq());

    PA_ON();
    const uint8_t timeout[3] = {0x00, 0x00, 0x00}; // no radio timeout; TxBusy() applies a software one
    HAL_StatusTypeDef st = WriteCommand(SX1262_CMD_SET_TX, timeout, 3);
    if (st != HAL_OK) {
        PA_OFF();
        return st;
    }

    txActive = true;
    txTimedOut = false;
    txOddIrq = 0;
    txOddStatus = 0;
    txOddTimeMs = 0;
    txOddCount = 0;
    txStart = HAL_GetTick();
    txTimeout = 2 * TimeOnAirMs(len) + 20;
    return HAL_OK;
}

/**
 * @brief  Check on the packet started by Transmit(); turns the PA off when it is done
 * @retval true while the packet is still being sent
 */
bool SX1262::TxBusy() {
    if (!txActive) {
        return false;
    }
    const uint16_t irq = GetIrqStatus();
    if (irq & ~SX1262_IRQ_TX_DONE) {
        if (txOddCount++ == 0) {
            txOddIrq = irq;
            txOddStatus = lastStatus;
            txOddTimeMs = HAL_GetTick() - txStart;
        }
    }
    const bool done = (irq & SX1262_IRQ_TX_DONE) != 0;
    // The radio's own TX timeout is never armed (SetTx timeout = 0), so its Timeout IRQ bit is not trusted
    // here: acting on a false one would abort a packet mid-air. The software timeout covers a stuck radio.
    const bool timedOut = (HAL_GetTick() - txStart > txTimeout);
    if (!done && !timedOut) {
        return true;
    }

    PA_OFF();
    txActive = false;
    txTimedOut = !done;
    ClearIrq();
    if (!done) {
        SetStandby(SX1262_STANDBY_XOSC);
    }
    return false;
}

/**
 * @brief  Send a packet and wait for it to finish (blocks for the packet's time on air)
 */
HAL_StatusTypeDef SX1262::TransmitBlocking(const uint8_t *data, uint8_t len) {
    RETURN_IF_ERROR(Transmit(data, len));
    while (TxBusy()) {}
    return txTimedOut ? HAL_TIMEOUT : HAL_OK;
}

/**
 * @brief  LoRa time on air (datasheet section 6.1.4) for the current settings, explicit header
 * @param  len: payload length in bytes
 * @retval milliseconds, rounded up
 */
uint32_t SX1262::TimeOnAirMs(uint8_t len) const {
    const double symbolS = (double)(1UL << sf) / (double)BandwidthHz(bw);
    const int de = (symbolS >= 16.38e-3) ? 1 : 0;
    double nPayload;
    double nPreamble = preambleLen + 4.25;
    if (sf <= 6) { // SF5/SF6 use a slightly different formula
        nPayload = 8.0 + ceil((8.0 * len + 16.0 * crc - 4.0 * sf + 20.0) / (4.0 * sf)) * (cr + 4);
        nPreamble += 2.0;
    } else {
        const double n = ceil((8.0 * len + 16.0 * crc - 4.0 * sf + 28.0) / (4.0 * (sf - 2 * de))) * (cr + 4);
        nPayload = 8.0 + (n > 0.0 ? n : 0.0);
    }
    return (uint32_t)ceil((nPreamble + nPayload) * symbolS * 1000.0);
}

/*
 * RECEIVE
 */

/**
 * @brief  Enter continuous receive; poll ReadPacket() for packets
 */
HAL_StatusTypeDef SX1262::StartReceive() {
    if (txActive) {
        return HAL_BUSY;
    }
    PA_OFF();
    RETURN_IF_ERROR(SetStandby(SX1262_STANDBY_XOSC));
    RETURN_IF_ERROR(SetPacketParams(SX1262_MAX_PACKET_LENGTH));
    RETURN_IF_ERROR(ClearIrq());
    const uint8_t timeout[3] = {0xFF, 0xFF, 0xFF}; // continuous receive
    return WriteCommand(SX1262_CMD_SET_RX, timeout, 3);
}

/**
 * @brief  Fetch a received packet if one is waiting
 * @param  buf: destination
 * @param  maxLen: size of buf; longer payloads are truncated
 * @retval -1 if no packet, -2 if a packet failed its CRC/header check, otherwise the number of bytes copied
 */
int16_t SX1262::ReadPacket(uint8_t *buf, uint8_t maxLen) {
    const uint16_t irq = GetIrqStatus();
    if (!(irq & SX1262_IRQ_RX_DONE)) {
        return -1;
    }
    ClearIrq();
    if (irq & (SX1262_IRQ_CRC_ERR | SX1262_IRQ_HEADER_ERR)) {
        return -2;
    }

    uint8_t bufStatus[2]; // payload length, start offset
    if (ReadCommand(SX1262_CMD_GET_RX_BUFFER_STATUS, bufStatus, 2) != HAL_OK) {
        return -1;
    }
    uint8_t pktStatus[3]; // RssiPkt, SnrPkt, SignalRssiPkt
    if (ReadCommand(SX1262_CMD_GET_PACKET_STATUS, pktStatus, 3) == HAL_OK) {
        lastRssi = (int8_t)(-(int16_t)pktStatus[0] / 2);
        lastSnr = (int8_t)((int8_t)pktStatus[1] / 4);
    }

    const uint8_t n = (bufStatus[0] < maxLen) ? bufStatus[0] : maxLen;
    if (ReadBuffer(bufStatus[1], buf, n) != HAL_OK) {
        return -1;
    }
    return n;
}

/*
 * MODE / STATUS
 */

/**
 * @param  mode: SX1262_STANDBY_RC or SX1262_STANDBY_XOSC
 */
HAL_StatusTypeDef SX1262::SetStandby(uint8_t mode) {
    return WriteCommand(SX1262_CMD_SET_STANDBY, &mode, 1);
}

uint8_t SX1262::GetStatus() {
    uint8_t tx[2] = {SX1262_CMD_GET_STATUS, NOP};
    uint8_t rx[2] = {0, 0};
    if (WaitBusy() != HAL_OK) {
        return 0;
    }
    CS_LOW();
    HAL_SPI_TransmitReceive(hspi, tx, rx, 2, SPI_TIMEOUT);
    CS_HIGH();
    return rx[1];
}

/*
 * LOW LEVEL FUNCTIONS
 */

HAL_StatusTypeDef SX1262::Reset() {
    CS_HIGH();
    HAL_GPIO_WritePin(LoRa_RST_GPIO_Port, LoRa_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(2);
    HAL_GPIO_WritePin(LoRa_RST_GPIO_Port, LoRa_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(5);
    return WaitBusy(100);
}

/**
 * @brief  Wait for the BUSY line to drop; every command must wait for this first
 * @param  timeout: ms; 0 uses 10 ms plus the TCXO startup delay (BUSY stays high while the TCXO starts)
 */
HAL_StatusTypeDef SX1262::WaitBusy(uint32_t timeout) {
    // BUSY can take up to 600 ns to rise after NSS goes high at the end of the previous command.
    // Polling before that reads "not busy" and the next command is silently dropped, so wait >1 us first.
    for (uint32_t i = 0; i < 600; i++) {
        __NOP();
    }
    if (timeout == 0) {
        timeout = 10 + tcxoDelayUs / 1000;
    }
    const uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(LoRa_BUSY_GPIO_Port, LoRa_BUSY_Pin) == GPIO_PIN_SET) {
        if (HAL_GetTick() - start >= timeout) {
            return HAL_TIMEOUT;
        }
    }
    return HAL_OK;
}

/**
 * @brief  Send an opcode followed by up to 15 parameter bytes
 */
HAL_StatusTypeDef SX1262::WriteCommand(uint8_t opcode, const uint8_t *params, uint8_t len) {
    uint8_t tx[16];
    if (len > sizeof(tx) - 1) {
        return HAL_ERROR;
    }
    tx[0] = opcode;
    if (len > 0) {
        memcpy(&tx[1], params, len);
    }
    RETURN_IF_ERROR(WaitBusy());
    CS_LOW();
    const HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, tx, len + 1, SPI_TIMEOUT);
    CS_HIGH();
    return st;
}

/**
 * @brief  Send an opcode and read back up to 6 bytes (the status byte after the opcode is skipped)
 */
HAL_StatusTypeDef SX1262::ReadCommand(uint8_t opcode, uint8_t *data, uint8_t len) {
    uint8_t tx[8] = {0};
    uint8_t rx[8] = {0};
    if (len > sizeof(rx) - 2) {
        return HAL_ERROR;
    }
    tx[0] = opcode;
    RETURN_IF_ERROR(WaitBusy());
    CS_LOW();
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(hspi, tx, rx, len + 2, SPI_TIMEOUT);
    CS_HIGH();
    memcpy(data, &rx[2], len);
    lastStatus = rx[1];
    return st;
}

HAL_StatusTypeDef SX1262::WriteRegister(uint16_t addr, const uint8_t *data, uint8_t len) {
    uint8_t params[15];
    if (len > sizeof(params) - 2) {
        return HAL_ERROR;
    }
    params[0] = (uint8_t)(addr >> 8);
    params[1] = (uint8_t)addr;
    memcpy(&params[2], data, len);
    return WriteCommand(SX1262_CMD_WRITE_REGISTER, params, len + 2);
}

HAL_StatusTypeDef SX1262::ReadRegister(uint16_t addr, uint8_t *data, uint8_t len) {
    uint8_t tx[12] = {0};
    uint8_t rx[12] = {0};
    if (len > sizeof(rx) - 4) {
        return HAL_ERROR;
    }
    tx[0] = SX1262_CMD_READ_REGISTER;
    tx[1] = (uint8_t)(addr >> 8);
    tx[2] = (uint8_t)addr;
    tx[3] = NOP;
    RETURN_IF_ERROR(WaitBusy());
    CS_LOW();
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(hspi, tx, rx, len + 4, SPI_TIMEOUT);
    CS_HIGH();
    memcpy(data, &rx[4], len);
    return st;
}

HAL_StatusTypeDef SX1262::WriteBuffer(uint8_t offset, const uint8_t *data, uint8_t len) {
    const uint8_t header[2] = {SX1262_CMD_WRITE_BUFFER, offset};
    RETURN_IF_ERROR(WaitBusy());
    CS_LOW();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, (uint8_t *)header, 2, SPI_TIMEOUT);
    if (st == HAL_OK) {
        st = HAL_SPI_Transmit(hspi, (uint8_t *)data, len, SPI_TIMEOUT);
    }
    CS_HIGH();
    return st;
}

HAL_StatusTypeDef SX1262::ReadBuffer(uint8_t offset, uint8_t *data, uint8_t len) {
    const uint8_t header[3] = {SX1262_CMD_READ_BUFFER, offset, NOP};
    uint8_t discard[3];
    memset(data, NOP, len); // clocked out as NOPs while the payload is read in place
    RETURN_IF_ERROR(WaitBusy());
    CS_LOW();
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(hspi, (uint8_t *)header, discard, 3, SPI_TIMEOUT);
    if (st == HAL_OK && len > 0) {
        st = HAL_SPI_TransmitReceive(hspi, data, data, len, SPI_TIMEOUT);
    }
    CS_HIGH();
    return st;
}

/**
 * @brief  Preamble, explicit (variable length) header, payload length, CRC, standard IQ
 */
HAL_StatusTypeDef SX1262::SetPacketParams(uint8_t payloadLen) {
    const uint8_t params[6] = {(uint8_t)(preambleLen >> 8), (uint8_t)preambleLen, 0x00, payloadLen,
                               (uint8_t)(crc ? 0x01 : 0x00), 0x00};
    return WriteCommand(SX1262_CMD_SET_PACKET_PARAMS, params, 6);
}

/**
 * @brief  Image rejection calibration for the band containing frequency (datasheet section 9.2.1)
 */
HAL_StatusTypeDef SX1262::CalibrateImage(uint32_t frequency) {
    uint8_t band[2];
    const uint32_t mhz = frequency / 1000000UL;
    if (mhz >= 902) { band[0] = 0xE1; band[1] = 0xE9; }
    else if (mhz >= 863) { band[0] = 0xD7; band[1] = 0xDB; }
    else if (mhz >= 779) { band[0] = 0xC1; band[1] = 0xC5; }
    else if (mhz >= 470) { band[0] = 0x75; band[1] = 0x81; }
    else { band[0] = 0x6B; band[1] = 0x6F; } // 430-440 MHz
    RETURN_IF_ERROR(WriteCommand(SX1262_CMD_CALIBRATE_IMAGE, band, 2));
    return WaitBusy(50 + tcxoDelayUs / 1000);
}

uint16_t SX1262::GetIrqStatus() {
    uint8_t d[2] = {0, 0};
    if (ReadCommand(SX1262_CMD_GET_IRQ_STATUS, d, 2) != HAL_OK) {
        return 0;
    }
    return (uint16_t)((d[0] << 8) | d[1]);
}

uint16_t SX1262::GetDeviceErrors() {
    uint8_t d[2] = {0, 0};
    if (ReadCommand(SX1262_CMD_GET_DEVICE_ERRORS, d, 2) != HAL_OK) {
        return 0xFFFF;
    }
    return (uint16_t)((d[0] << 8) | d[1]);
}

HAL_StatusTypeDef SX1262::ClearDeviceErrors() {
    const uint8_t params[2] = {0x00, 0x00};
    return WriteCommand(SX1262_CMD_CLEAR_DEVICE_ERRORS, params, 2);
}

HAL_StatusTypeDef SX1262::ClearIrq(uint16_t mask) {
    const uint8_t params[2] = {(uint8_t)(mask >> 8), (uint8_t)mask};
    return WriteCommand(SX1262_CMD_CLEAR_IRQ_STATUS, params, 2);
}

uint32_t SX1262::BandwidthHz(uint8_t bw) {
    switch (bw) {
        case SX1262_LORA_BW_7_8:   return 7810;
        case SX1262_LORA_BW_10_4:  return 10420;
        case SX1262_LORA_BW_15_6:  return 15630;
        case SX1262_LORA_BW_20_8:  return 20830;
        case SX1262_LORA_BW_31_25: return 31250;
        case SX1262_LORA_BW_41_7:  return 41670;
        case SX1262_LORA_BW_62_5:  return 62500;
        case SX1262_LORA_BW_125_0: return 125000;
        case SX1262_LORA_BW_250_0: return 250000;
        case SX1262_LORA_BW_500_0: return 500000;
        default:                   return 125000;
    }
}
