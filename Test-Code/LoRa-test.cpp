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

// 915 MHz, SF7, 250 kHz, CR 4/5, 0 dBm into the external PA (same link settings as the original C driver test)
SX1262 radio(&LoRa_SPI_HANDLE, 915000000);

int cpp_main()
{
    SerialPrintln((uint8_t*)"\r\n\n--- LoRa Transmit Test ---");

    while (radio.Init() != HAL_OK) {
        SerialPrintln((uint8_t*)"LoRa init failed, retrying...");
        HAL_Delay(1000);
    }
    sprintf((char*)usbTxBuf, "LoRa init OK. Time on air for 12 bytes: %lu ms", radio.TimeOnAirMs(12));
    SerialPrintln(usbTxBuf);

    uint32_t count = 0;
    while (1)
    {
        // non-blocking send: start the packet, then poll until it has gone out
        uint32_t start = HAL_GetTick();
        if (radio.Transmit((uint8_t*)"Hello World!", 12) != HAL_OK) {
            SerialPrintln((uint8_t*)"Transmit start failed");
        }
        while (radio.TxBusy()) {}

        uint32_t elapsed = HAL_GetTick() - start;

        // Any IRQ read during the packet with a bit other than TxDone (0x0001) set is unexpected:
        // print the first one and how many there were, plus the radio state afterwards
        if (radio.txOddCount > 0) {
            sprintf((char*)usbTxBuf, "Packet %lu %s in %lu ms | odd IRQ x%lu, first 0x%04X status 0x%02X at %lu ms | errors 0x%04X",
                    count, radio.txTimedOut ? "TIMED OUT" : "sent", elapsed,
                    radio.txOddCount, radio.txOddIrq, radio.txOddStatus, radio.txOddTimeMs, radio.GetDeviceErrors());
        } else {
            sprintf((char*)usbTxBuf, "Packet %lu %s in %lu ms", count,
                    radio.txTimedOut ? "TIMED OUT" : "sent", elapsed);
        }
        count++;
        SerialPrintln(usbTxBuf);

        HAL_Delay(1000);
    }
}
