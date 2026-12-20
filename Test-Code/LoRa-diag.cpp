// LoRa TCXO sweep + transmit diagnostic: paste into cpp_main.cpp.
// 1) Tries Init() with each TCXO voltage / startup delay and reports whether the TCXO starts and calibration passes.
// 2) Re-initialises with the best passing setting and sends 4 packets, printing a timeline of radio
//    status / IRQ flags / BUSY changes and the device error register for each.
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

static const char* ModeName(uint8_t status) {
    switch ((status >> 4) & 0x7) {
        case 2: return "STBY_RC";
        case 3: return "STBY_XOSC";
        case 4: return "FS";
        case 5: return "RX";
        case 6: return "TX";
        default: return "?";
    }
}

static void Print(const char* s) {
    SerialPrintln((uint8_t*)s);
    HAL_Delay(5); // let the USB transfer finish so the next line is not dropped
}

struct Event { uint32_t us; uint16_t irq; uint8_t status; uint8_t busy; };

static void SendPackets(int count) {
    char line[160];
    const uint32_t cyclesPerUs = HAL_RCC_GetHCLKFreq() / 1000000;
    for (int pkt = 0; pkt < count; pkt++) {
        Event ev[24];
        int nev = 0;
        radio.ClearDeviceErrors();

        const uint32_t t0 = DWT->CYCCNT;
        HAL_StatusTypeDef txSt = radio.Transmit((uint8_t*)"Hello World!", 12);
        const uint32_t txUs = (DWT->CYCCNT - t0) / cyclesPerUs;

        // record every change of IRQ flags / chip mode / BUSY for 200 ms
        uint16_t lastIrq = 0xFFFF; uint8_t lastStatus = 0xFF; uint8_t lastBusy = 0xFF;
        while ((DWT->CYCCNT - t0) / cyclesPerUs < 200000) {
            uint8_t busy = HAL_GPIO_ReadPin(LoRa_BUSY_GPIO_Port, LoRa_BUSY_Pin);
            uint16_t irq = radio.GetIrqStatus();
            uint8_t s = radio.GetStatus();
            if ((irq != lastIrq || (s & 0x70) != (lastStatus & 0x70) || busy != lastBusy) && nev < 24) {
                ev[nev++] = { (DWT->CYCCNT - t0) / cyclesPerUs, irq, s, busy };
                lastIrq = irq; lastStatus = s; lastBusy = busy;
            }
        }
        while (radio.TxBusy()) {} // turn the PA off and clean up
        uint16_t errors = radio.GetDeviceErrors();

        snprintf(line, sizeof(line), "pkt %d: Transmit()=%d in %lu us | device errors 0x%04X | %d events:",
                 pkt, txSt, txUs, errors, nev);
        Print(line);
        for (int i = 0; i < nev; i++) {
            snprintf(line, sizeof(line), "   +%6lu us  irq 0x%04X  status 0x%02X %-9s cmd %d  busy %d",
                     ev[i].us, ev[i].irq, ev[i].status, ModeName(ev[i].status), (ev[i].status >> 1) & 0x7, ev[i].busy);
            Print(line);
        }
        HAL_Delay(500);
    }
}

int cpp_main()
{
    // DWT cycle counter for microsecond timestamps
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_Delay(3000); // time to open the serial monitor
    Print("--- LoRa TCXO sweep ---");
    Print("errors: 0x01-0x10 calibration, 0x20 XOSC start, 0x40 PLL lock, 0x100 PA ramp | Init: 0 OK, 1 ERROR, 3 TIMEOUT");

    const uint8_t voltages[] = {SX1262_DIO3_OUTPUT_3_0, SX1262_DIO3_OUTPUT_2_7, SX1262_DIO3_OUTPUT_3_3};
    const char* voltNames[] = {"3.0V", "2.7V", "3.3V"};
    const uint32_t delays[] = {5000, 10000, 20000, 50000};

    char line[160];
    int bestV = -1, bestD = -1;
    for (int d = 0; d < 4; d++) {
        for (int v = 0; v < 3; v++) {
            radio.SetTcxo(voltages[v], delays[d]);
            uint32_t start = HAL_GetTick();
            HAL_StatusTypeDef st = radio.Init(true);
            uint32_t ms = HAL_GetTick() - start;
            uint8_t status = radio.GetStatus();
            snprintf(line, sizeof(line), "TCXO %s delay %2lu ms: Init()=%d in %3lu ms | status 0x%02X %-9s | errors 0x%04X",
                     voltNames[v], delays[d] / 1000, st, ms, status, ModeName(status), radio.GetDeviceErrors());
            Print(line);
            if (st == HAL_OK && bestV < 0) { bestV = v; bestD = d; }
        }
    }

    if (bestV < 0) {
        Print("--- no TCXO setting passed; transmit test with 3.3V / 50 ms and no recalibration ---");
        radio.SetTcxo(SX1262_DIO3_OUTPUT_3_3, 50000);
        radio.Init(false);
    } else {
        snprintf(line, sizeof(line), "--- best: %s, %lu ms; transmit test ---", voltNames[bestV], delays[bestD] / 1000);
        Print(line);
        radio.SetTcxo(voltages[bestV], delays[bestD]);
        radio.Init(true);
    }
    SendPackets(4);
    Print("--- done ---");
    while (1) {}
}
