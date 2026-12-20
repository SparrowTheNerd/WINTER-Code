// LoRa SPI read-integrity diagnostic: paste into cpp_main.cpp.
// Background: while a packet is being sent, some GetIrqStatus reads come back as 0x6300 (unused bits) with a
// valid TX status byte, only on every other packet. This sends packets under five setups, 8 packets each,
// polling the IRQ register with raw SPI reads, to see which setup makes the bad reads go away:
//   BASE   - current settings: SPI 12 MHz, pins float between transfers, PA on
//   PA-OFF - PA enable forced low during TX (no 0.5 W RF next to the board; the SDR may still see a weak signal)
//   SLOW   - SPI at 6 MHz
//   KEEPIO - SPI pins kept driven between transfers (MasterKeepIOState)
//   NOIRQ  - interrupts disabled during each read, so nothing can stretch the chip-select window
// Before each packet the radio is also polled for 20 ms in standby as a control.
#include "main.h"
#include "spi.h"
#include "usb_device.h"
#include "gpio.h"

#include "cpp_main.h"
#include "usbd_cdc_if.h"
#include "abstract.h"
#include <stdio.h>

#include "SX1262.h"

uint8_t usbTxBuf[USBBUF_MAXLEN];
uint16_t usbTxBufLen;

SX1262 radio(&LoRa_SPI_HANDLE, 915000000);

static uint32_t cyclesPerUs = 1;
static inline uint32_t Micros() { return DWT->CYCCNT / cyclesPerUs; }

static void Print(const char* s) {
    SerialPrintln((uint8_t*)s);
    HAL_Delay(5); // let the USB transfer finish so the next line is not dropped
}

static void SpiConfig(uint32_t prescaler, uint32_t keepIO) {
    LoRa_SPI_HANDLE.Init.BaudRatePrescaler = prescaler;
    LoRa_SPI_HANDLE.Init.MasterKeepIOState = keepIO;
    HAL_SPI_Init(&LoRa_SPI_HANDLE);
}

struct RawRead {
    uint8_t rx[4];      // [status at opcode, status, IRQ high, IRQ low]
    uint8_t busyBefore; // BUSY pin just before chip select went low
    uint8_t busyAfter;  // BUSY pin just after chip select went high
    uint32_t us;        // time of the read, relative to the window start
    uint16_t Irq() const { return (uint16_t)((rx[2] << 8) | rx[3]); }
};

// GetIrqStatus done by hand so the raw bytes and the BUSY line can be seen
static bool ReadIrqRaw(RawRead& r, bool noIrq, uint32_t t0) {
    for (volatile uint32_t i = 0; i < 600; i++) {} // BUSY can take up to 600 ns to rise after the last command
    const uint32_t start = Micros();
    while (HAL_GPIO_ReadPin(LoRa_BUSY_GPIO_Port, LoRa_BUSY_Pin) == GPIO_PIN_SET) {
        if (Micros() - start > 5000) return false;
    }
    const uint8_t tx[4] = {SX1262_CMD_GET_IRQ_STATUS, 0x00, 0x00, 0x00};
    if (noIrq) __disable_irq();
    r.busyBefore = HAL_GPIO_ReadPin(LoRa_BUSY_GPIO_Port, LoRa_BUSY_Pin);
    HAL_GPIO_WritePin(LoRa_CS_GPIO_Port, LoRa_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&LoRa_SPI_HANDLE, (uint8_t*)tx, r.rx, 4, 10);
    HAL_GPIO_WritePin(LoRa_CS_GPIO_Port, LoRa_CS_Pin, GPIO_PIN_SET);
    r.busyAfter = HAL_GPIO_ReadPin(LoRa_BUSY_GPIO_Port, LoRa_BUSY_Pin);
    if (noIrq) __enable_irq();
    r.us = Micros() - t0;
    return st == HAL_OK;
}

static void RunConfig(const char* name, bool paOff, bool noIrq, int packets) {
    char line[200];
    for (int pkt = 0; pkt < packets; pkt++) {
        // control: 20 ms of reads in standby, where the IRQ register should read 0
        uint32_t stbyReads = 0, stbyOdd = 0, stbyFail = 0;
        uint16_t stbyFirst = 0;
        uint32_t t0 = Micros();
        while (Micros() - t0 < 20000) {
            RawRead r;
            if (!ReadIrqRaw(r, noIrq, t0)) { stbyFail++; continue; }
            stbyReads++;
            if (r.Irq() != 0) { if (stbyOdd++ == 0) stbyFirst = r.Irq(); }
        }

        // packet: poll until a clean TxDone read or 60 ms
        HAL_StatusTypeDef txSt = radio.Transmit((uint8_t*)"Hello World!", 12);
        if (paOff) HAL_GPIO_WritePin(LoRa_PA_EN_GPIO_Port, LoRa_PA_EN_Pin, GPIO_PIN_RESET);
        t0 = Micros();
        uint32_t txReads = 0, txOdd = 0, txFail = 0, doneUs = 0;
        RawRead first = {}, next = {};
        bool haveNext = false;
        while (Micros() - t0 < 60000) {
            RawRead r;
            if (!ReadIrqRaw(r, noIrq, t0)) { txFail++; continue; }
            txReads++;
            if (txOdd > 0 && !haveNext) { next = r; haveNext = true; }
            if (r.Irq() & ~SX1262_IRQ_TX_DONE) {
                if (txOdd++ == 0) first = r;
            } else if (r.Irq() == SX1262_IRQ_TX_DONE) {
                doneUs = r.us;
                break;
            }
        }
        while (radio.TxBusy()) {} // PA off and IRQ clear, as normal

        int n = snprintf(line, sizeof(line), "%-6s pkt %d: tx=%d done %5lu us | stby odd %lu/%lu",
                         name, pkt, txSt, doneUs, stbyOdd, stbyReads);
        if (stbyOdd) n += snprintf(line + n, sizeof(line) - n, " (0x%04X)", stbyFirst);
        n += snprintf(line + n, sizeof(line) - n, " | tx odd %lu/%lu", txOdd, txReads);
        if (stbyFail || txFail) n += snprintf(line + n, sizeof(line) - n, " | busy/spi fail %lu/%lu", stbyFail, txFail);
        Print(line);
        if (txOdd) {
            snprintf(line, sizeof(line), "      first odd: rx %02X %02X %02X %02X busy %d->%d at %lu us | next read: rx %02X %02X %02X %02X",
                     first.rx[0], first.rx[1], first.rx[2], first.rx[3], first.busyBefore, first.busyAfter, first.us,
                     next.rx[0], next.rx[1], next.rx[2], next.rx[3]);
            Print(line);
        }
        HAL_Delay(1000);
    }
}

int cpp_main()
{
    // DWT cycle counter for microsecond timestamps
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cyclesPerUs = HAL_RCC_GetHCLKFreq() / 1000000;

    HAL_Delay(3000); // time to open the serial monitor
    Print("--- LoRa SPI read diagnostic ---");
    while (radio.Init() != HAL_OK) {
        Print("LoRa init failed, retrying...");
        HAL_Delay(1000);
    }
    Print("odd = IRQ read with any bit besides TxDone (0x0001) set; rx = [status, status, IRQ hi, IRQ lo]");

    const uint32_t basePrescaler = LoRa_SPI_HANDLE.Init.BaudRatePrescaler;
    const uint32_t baseKeepIO = LoRa_SPI_HANDLE.Init.MasterKeepIOState;
    const int packets = 8;

    RunConfig("BASE", false, false, packets);
    RunConfig("PA-OFF", true, false, packets);

    SpiConfig(SPI_BAUDRATEPRESCALER_32, baseKeepIO);
    RunConfig("SLOW", false, false, packets);

    SpiConfig(basePrescaler, SPI_MASTER_KEEP_IO_STATE_ENABLE);
    RunConfig("KEEPIO", false, false, packets);

    SpiConfig(basePrescaler, baseKeepIO);
    RunConfig("NOIRQ", false, true, packets);

    Print("--- done ---");
    while (1) {}
}
