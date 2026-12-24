/**
 * @file lps22hb.cpp
 * @author Daan Pape <daan@dptechnics.com> Arnoud Devoogdt <arnoud@dptechnics.com>
 * @date 8 October 2026
 * @version 1.6.1
 * @copyright DPTechnics bv <info@dptechnics.com>
 * @brief Walter Modem library examples
 *
 * @section LICENSE
 *
 * Copyright (C) 2026, DPTechnics bv
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *
 *   2. Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *
 *   3. Neither the name of DPTechnics bv nor the names of its contributors may
 *      be used to endorse or promote products derived from this software
 *      without specific prior written permission.
 *
 *   4. This software, with or without modification, must only be used with a
 *      Walter board from DPTechnics bv.
 *
 *   5. Any software provided in binary form under this license must not be
 *      reverse engineered, decompiled, modified and/or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY DPTECHNICS BV “AS IS” AND ANY EXPRESS OR IMPLIED
 * WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL DPTECHNICS BV OR CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * @section DESCRIPTION
 *
 * This file contains drivers for the Walter Feels carrier board
 */

#include <Wire.h>
#include <math.h>

#include "lps22hb.h"

#define LPS22HB_ADDRESS 0x5C
#define LPS22HB_ONE_SHOT_TIMEOUT_MS 100

#define LPS22HB_WHO_AM_I_REG 0x0f
#define LPS22HB_CTRL2_REG 0x11
#define LPS22HB_STATUS_REG 0x27
#define LPS22HB_PRESS_OUT_XL_REG 0x28
#define LPS22HB_PRESS_OUT_L_REG 0x29
#define LPS22HB_PRESS_OUT_H_REG 0x2a
#define LPS22HB_TEMP_OUT_L_REG 0x2b
#define LPS22HB_TEMP_OUT_H_REG 0x2c

LPS22HB::LPS22HB(TwoWire& wire) : _wire(&wire), _initialized(false)
{
}

int LPS22HB::begin()
{
  if(i2cRead(LPS22HB_WHO_AM_I_REG) != 0xb1) {
    // Other sensors may still be using the same I2C bus.
    _initialized = false;
    return 0;
  }

  _initialized = true;
  return 1;
}

void LPS22HB::end()
{
#if defined(WIRE_HAS_END) && WIRE_HAS_END
  _wire->end();
#endif
  _initialized = false;
}

float LPS22HB::readPressure(int units)
{
  if(!_initialized || !i2cWrite(LPS22HB_CTRL2_REG, 0x01)) {
    return NAN;
  }

  // ONE_SHOT clears when the conversion finishes. A failed read is not a busy flag.
  const uint32_t start = millis();
  while(true) {
    const int ctrl = i2cRead(LPS22HB_CTRL2_REG);
    if(ctrl < 0) {
      return NAN;
    }
    if((ctrl & 0x01) == 0) {
      break;
    }
    if(millis() - start >= LPS22HB_ONE_SHOT_TIMEOUT_MS) {
      return NAN;
    }
    delay(1);
  }

  const int xl = i2cRead(LPS22HB_PRESS_OUT_XL_REG);
  const int low = i2cRead(LPS22HB_PRESS_OUT_L_REG);
  const int high = i2cRead(LPS22HB_PRESS_OUT_H_REG);
  if(xl < 0 || low < 0 || high < 0) {
    return NAN;
  }

  const float reading = (xl | (low << 8) | (high << 16)) / 40960.0;
  if(units == MILLIBAR) { // 1 kPa = 10 millibar
    return reading * 10;
  } else if(units == PSI) { // 1 kPa = 0.145038 PSI
    return reading * 0.145038;
  }
  return reading;
}

float LPS22HB::readTemperature(void)
{
  if(!_initialized) {
    return NAN;
  }
  const int low = i2cRead(LPS22HB_TEMP_OUT_L_REG);
  const int high = i2cRead(LPS22HB_TEMP_OUT_H_REG);
  if(low < 0 || high < 0) {
    return NAN;
  }
  return (int16_t) ((high << 8) | low) / 100.0f;
}

int LPS22HB::i2cRead(uint8_t reg)
{
  _wire->beginTransmission(LPS22HB_ADDRESS);
  if(_wire->write(reg) != 1) {
    _wire->endTransmission();
    return -1;
  }
  if(_wire->endTransmission(false) != 0) {
    return -1;
  }

  if(_wire->requestFrom(LPS22HB_ADDRESS, 1) != 1) {
    return -1;
  }

  return _wire->read();
}

int LPS22HB::i2cWrite(uint8_t reg, uint8_t val)
{
  _wire->beginTransmission(LPS22HB_ADDRESS);
  const bool written = _wire->write(reg) == 1 && _wire->write(val) == 1;
  if(_wire->endTransmission() != 0 || !written) {
    return 0;
  }

  return 1;
}
