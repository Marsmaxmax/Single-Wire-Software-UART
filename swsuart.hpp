// Single-Wire Software UART
#pragma once

#include "main.h"
#include "stm32g0b1xx.h"
#include <cstdint>


class SWSUART {
public:
    SWSUART(GPIO_TypeDef* uartPort, uint16_t uartPin);

    void init();

    bool send(const uint8_t* data, uint8_t len, uint8_t rxLen = 0);
    bool busy() const { return busy_; }

    bool rxDone() const { return rxDone_; }
    bool rxOk()   const { return rxOk_; }
    const uint8_t* rxData() const { return rx_; }

    static void onTick();

private:
    void tick();
    GPIO_TypeDef* port_;
    uint16_t pin_;
    uint8_t  pinNum_;
    volatile bool busy_;
    uint8_t byteIdx_, bitPos_, len_;
    uint8_t buf_[12];

    enum RxState {RX_OFF, RX_WAIT_START, RX_SAMPLE};
    RxState  rxState_ = RX_OFF;
    uint8_t  rx_[8];
    uint8_t  rxExpected_ = 0, rxPos_ = 0, rxBit_ = 0, rxByte_ = 0;
    uint8_t  rxTick_ = 0, rxNext_ = 0;
    uint16_t rxTimeout_ = 0;
    bool     lastHigh_ = false;
    volatile bool rxDone_ = false, rxOk_ = false;
    
    void rxTick();
    void finishRx(bool ok);

    static SWSUART* active_;
};