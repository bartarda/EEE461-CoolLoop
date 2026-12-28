#ifndef MICROS_H
#define MICROS_H

#include "main.h"

/* Mikrosaniye sayacı: TIM2, 1 MHz, 32 bit. fan_init() başlatır.
   71.6 dakikada bir başa döner; iki okumanın farkı yine doğru çıkar. */
static inline uint32_t micros(void) { return TIM2->CNT; }

#endif
