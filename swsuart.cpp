#include "swsuart.hpp"
#include "stm32g0b1xx.h"
#include "stm32g0xx_hal_gpio.h"
#include "stm32g0xx_hal_tim.h"
#include <cstdint>
#include "tim.h"

constexpr uint32_t TIMER_HZ = 64000000; //65 mhz
constexpr uint32_t BAUD     = 9600;
constexpr uint32_t ARR_TX   = TIMER_HZ / BAUD - 1;
constexpr uint32_t ARR_RX   = TIMER_HZ / (4 * BAUD) - 1;



SWSUART::SWSUART(GPIO_TypeDef* port, uint16_t pin):
        port_(port), 
        pin_(pin), 
        pinNum_(__builtin_ctz(pin)), 
        busy_(false),
        len_(0),
        byteIdx_(0),
        bitPos_(0) {}

SWSUART* SWSUART::active_ = nullptr;

void SWSUART::init() {

    GPIO_InitTypeDef g = {};
    g.Pin = pin_;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port_, &g);
    port_->BSRR = pin_; // Set pin high

    HAL_TIM_Base_Stop_IT(&htim6);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);

    busy_ = false;
    byteIdx_ = bitPos_ = len_ = 0;
}

bool SWSUART::send(const uint8_t* data, uint8_t len, uint8_t rxLen) {
    if (busy_ || len == 0 || len > sizeof(buf_) || rxLen > sizeof(rx_)) return false;
    for (uint8_t i =  0; i< len; i++) buf_[i] = data[i];
    len_ = len;
    byteIdx_ = 0;
    bitPos_ = 1;

    busy_ = true;
    active_ = this;

    port_ -> BSRR = pin_;
    port_ -> MODER = (port_ -> MODER &  ~(3u << (2* pinNum_))) | (1u << (2* pinNum_)); 
    port_ -> BSRR = (uint32_t)pin_ << 16;

    rxExpected_ = rxLen;
    rxDone_ = false;  rxOk_ = false;
    __HAL_TIM_SET_AUTORELOAD(&htim6, ARR_TX);
    __HAL_TIM_SET_COUNTER(&htim6, 0);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim6);
    return true;
}

void SWSUART::onTick() {
    if (active_) active_->tick();
}

void SWSUART::tick() {
    if (rxState_ != RX_OFF) { rxTick(); return; }
    if(bitPos_ <= 8){
        bool bit = (buf_[byteIdx_] >> (bitPos_ - 1)) & 1;
        port_->BSRR = bit ? pin_ : (uint32_t)pin_ << 16;
        bitPos_++;
    } else if(bitPos_ ==9) {
        port_ -> BSRR = pin_;
        bitPos_++;
    } else {
        if(++byteIdx_ >= len_) {
            port_->MODER &= ~(3u << (2 * pinNum_));
            if(rxExpected_==0){
                HAL_TIM_Base_Stop_IT(&htim6);
                active_ = nullptr;
                busy_ = false;
            } else {
                __HAL_TIM_SET_AUTORELOAD(&htim6, ARR_RX);
                __HAL_TIM_SET_COUNTER(&htim6, 0);
                rxPos_ = 0; rxTimeout_ = 0; lastHigh_ = false; 
                rxState_ = RX_WAIT_START;
            }
        } else {
            port_ -> BSRR = (uint32_t)pin_ << 16;
            bitPos_ = 1;
        }
    }
}

void SWSUART::rxTick() {
    bool v = (port_->IDR & pin_) != 0;

    if (rxState_ == RX_WAIT_START) {
        if (v) {
            lastHigh_ = true;
        } else if (lastHigh_) {                 // fallende Flanke
            rxState_ = RX_SAMPLE;
            rxTick_ = 0;  rxBit_ = 0;  rxNext_ = 2;   // erste Probe in der Startbit-Mitte
            return;
        }
        if (++rxTimeout_ > 600) finishRx(false);      // ca. 150 Bitzeiten
        return;
    }

    if (++rxTick_ != rxNext_) return;                 // nur in der Bitmitte abtasten
    rxNext_ += 4;

    switch (rxBit_) {
    case 0:                                           // Startbit muss noch Low sein
        if (v) { rxState_ = RX_WAIT_START; lastHigh_ = true; return; }   // Glitch
        break;
    case 9:                                           // Stoppbit muss High sein
        if (!v) { finishRx(false); return; }
        rx_[rxPos_++] = rxByte_;
        if (rxPos_ >= rxExpected_) { finishRx(true); return; }
        rxState_ = RX_WAIT_START;  lastHigh_ = true;  rxTimeout_ = 0;
        return;
    default:                                          // Datenbits, LSB zuerst
        rxByte_ = (rxByte_ >> 1) | (v ? 0x80 : 0x00);
    }
    rxBit_++;
}

void SWSUART::finishRx(bool ok) {
    HAL_TIM_Base_Stop_IT(&htim6);
    rxState_ = RX_OFF;
    rxOk_ = ok;  rxDone_ = true;
    active_ = nullptr;
    busy_ = false;
}

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim->Instance == TIM6) SWSUART::onTick();
}