/**
 * @file ltc4015.cpp
 * @author Daan Pape <daan@dptechnics.com>
 * @author Arnoud Devoogdt <arnoud@dptechnics.com>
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

#include <esp_log.h>
#include <Wire.h>
#include <Arduino.h>
#include <math.h>
#include "ltc4015.h"

const char* bat_chem_str[] = { "Li Ion", "LiFePO4", "Lead Acid" };

static const char* _logtag = "[LTC4015]";
static constexpr uint8_t address = WFEELS_ADDR_LTC4015 >> 1;

void LTC4015::initialize(unsigned char _Rsnsi, unsigned char _Rsnsb)
{
  _rsnsi = _Rsnsi;
  _rsnsb = _Rsnsb;
  suspend_charging();
  printinfo();
}

void LTC4015::printinfo()
{
  get_battery_info();
  if(_chemistry == INVALID) {
    ESP_LOGE(_logtag, "Cannot determine battery configuration");
    return;
  }
  ESP_LOGI(_logtag, "Battery : %s", bat_chem_str[_chemistry]);
  ESP_LOGI(_logtag, "Cells : %u", _cell_count);

  uint16_t setting;
  if(_is_programmable && try_read_word(LTC4015_REG_VCHARGE_SETTING, setting)) {
    float voltage;
    if(_chemistry == LEAD_ACID) {
      voltage = 2.0f + (setting & 63) / 105.0f;
    } else {
      voltage = (_chemistry == LI_ION ? 3.8125f : 3.4125f) + (setting & 31) / 80.0f;
    }
    ESP_LOGI(_logtag, "Charge voltage setting per cell : %.2fV", voltage);
  }
  if(_rsnsb && try_read_word(LTC4015_REG_ICHARGE_TARGET, setting)) {
    ESP_LOGI(_logtag, "Charge current setting : %.2fA", ((setting & 31) + 1.0f) / _rsnsb);
  }
}

void LTC4015::set_vin_uvcl_setting(uint8_t code)
{
  _write_word(LTC4015_REG_VIN_UVCL_SETTING, (unsigned short) code);
}

void LTC4015::set_input_voltage_limit(float hi, float lo)
{
  _write_word(LTC4015_REG_VIN_LO_ALERT_LIMIT, 0);
  _write_word(LTC4015_REG_VIN_HI_ALERT_LIMIT, 0);
}

void LTC4015::set_system_voltage_limit(float hi, float lo)
{
  _write_word(LTC4015_REG_VSYS_LO_ALERT_LIMIT, 0);
  _write_word(LTC4015_REG_VSYS_HI_ALERT_LIMIT, 0);
}

void LTC4015::set_battery_voltage_limit(float hi, float lo)
{
  _write_word(LTC4015_REG_VBAT_LO_ALERT_LIMIT, 0);
  _write_word(LTC4015_REG_VBAT_HI_ALERT_LIMIT, 0);
}

void LTC4015::set_input_current_limit(float hi)
{
  _write_word(LTC4015_REG_IIN_HI_ALERT_LIMIT, 0);
}

void LTC4015::set_battery_current_limit(float lo)
{
  _write_word(LTC4015_REG_IBAT_LO_ALERT_LIMIT, 0);
}

void LTC4015::set_die_temp_limit(float hi)
{
  _write_word(LTC4015_REG_DIE_TEMP_HI_ALERT_LIMIT, 0);
}

void LTC4015::set_bsr_limit(float hi)
{
  _write_word(LTC4015_REG_BSR_HI_ALERT_LIMIT, 0);
}

void LTC4015::set_ntc_limit(float hi, float lo)
{
  _write_word(LTC4015_REG_NTC_RATIO_HI_ALERT_LIMIT, 0);
  _write_word(LTC4015_REG_NTC_RATIO_LO_ALERT_LIMIT, 0);
}

void LTC4015::set_qcount(uint16_t qcount_val)
{
  _write_word(LTC4015_REG_QCOUNT, qcount_val);
}

uint16_t LTC4015::get_qcount()
{
  return (uint16_t) read_word(LTC4015_REG_QCOUNT);
}

void LTC4015::set_coulomb_counter(uint16_t qcount_init, uint16_t prescale_factor,
                                  uint16_t lo_alert_lim, uint16_t hi_alert_lim)
{
  _write_word(LTC4015_REG_QCOUNT, qcount_init);
  _write_word(LTC4015_REG_QCOUNT_PRESCALE_FACTOR, prescale_factor);
  _write_word(LTC4015_REG_QCOUNT_LO_ALERT_LIMIT, lo_alert_lim);
  _write_word(LTC4015_REG_QCOUNT_HI_ALERT_LIMIT, hi_alert_lim);
}

void LTC4015::en_meas_sys_valid_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, meas_sys_valid);
}
void LTC4015::dis_meas_sys_valid_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, meas_sys_valid);
}
void LTC4015::en_qcount_lo_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, qcount_lo);
}
void LTC4015::dis_qcount_lo_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, qcount_lo);
}
void LTC4015::en_qcount_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, qcount_hi);
}
void LTC4015::dis_qcount_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, qcount_hi);
}
void LTC4015::en_vbat_lo_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, vbat_lo);
}
void LTC4015::dis_vbat_lo_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, vbat_lo);
}
void LTC4015::en_vbat_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, vbat_hi);
}
void LTC4015::dis_vbat_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, vbat_hi);
}
void LTC4015::en_vin_lo_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, vin_lo);
}
void LTC4015::dis_vin_lo_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, vin_lo);
}
void LTC4015::en_vin_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, vin_hi);
}
void LTC4015::dis_vin_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, vin_hi);
}
void LTC4015::en_vsys_lo_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, vsys_lo);
}
void LTC4015::dis_vsys_lo_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, vsys_lo);
}
void LTC4015::en_vsys_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, vsys_hi);
}
void LTC4015::dis_vsys_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, vsys_hi);
}
void LTC4015::en_iin_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, iin_hi);
}
void LTC4015::dis_iin_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, iin_hi);
}
void LTC4015::en_ibat_lo_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, ibat_lo);
}
void LTC4015::dis_ibat_lo_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, ibat_lo);
}
void LTC4015::en_die_temp_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, die_temp_hi);
}
void LTC4015::dis_die_temp_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, die_temp_hi);
}
void LTC4015::en_bsr_hi_alert()
{
  _set_bit(LTC4015_REG_EN_LIMIT_ALERTS, bsr_hi);
}
void LTC4015::dis_bsr_hi_alert()
{
  _clr_bit(LTC4015_REG_EN_LIMIT_ALERTS, bsr_hi);
}
void LTC4015::en_ntc_ratio_hi_alert()
{
}
void LTC4015::dis_ntc_ratio_hi_alert()
{
}
void LTC4015::en_ntc_ratio_lo_alert()
{
}
void LTC4015::dis_ntc_ratio_lo_alert()
{
}
void LTC4015::enable_limit_alerts(unsigned short alert)
{
  _write_word(LTC4015_REG_EN_LIMIT_ALERTS, alert);
}

void LTC4015::enable_charger_state_alerts(unsigned short alert)
{
  _write_word(LTC4015_REG_EN_CHARGER_STATE_ALERTS, alert);
}

void LTC4015::en_uvcl_limit_alert()
{
  _set_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, vin_uvcl_active);
}
void LTC4015::dis_uvcl_limit_alert()
{
  _clr_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, vin_uvcl_active);
}
void LTC4015::en_iin_limit_alert()
{
  _set_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, iin_limit_active);
}
void LTC4015::dis_iin_limit_alert()
{
  _clr_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, iin_limit_active);
}
void LTC4015::en_cc_alert()
{
  _set_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, constant_current);
}
void LTC4015::dis_cc_alert()
{
  _clr_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, constant_current);
}
void LTC4015::en_cv_alert()
{
  _set_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, constant_voltage);
}
void LTC4015::dis_cv_alert()
{
  _clr_bit(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, constant_voltage);
}
void LTC4015::enable_charger_status_alerts(unsigned short alert)
{
  _write_word(LTC4015_REG_EN_CHARGE_STATUS_ALERTS, alert);
}

void LTC4015::suspend_charging()
{
  _set_bit(LTC4015_REG_CONFIG_BITS, suspend_charger);
}
void LTC4015::start_charging()
{
  _clr_bit(LTC4015_REG_CONFIG_BITS, suspend_charger);
}
void LTC4015::enable_mppt()
{
  _set_bit(LTC4015_REG_CONFIG_BITS, mppt_en_i2c);
}
void LTC4015::disable_mppt()
{
  _clr_bit(LTC4015_REG_CONFIG_BITS, mppt_en_i2c);
}
void LTC4015::enable_force_telemetry()
{
  _set_bit(LTC4015_REG_CONFIG_BITS, force_meas_sys_on);
}
void LTC4015::disable_force_telemetry()
{
  _clr_bit(LTC4015_REG_CONFIG_BITS, force_meas_sys_on);
}
void LTC4015::enable_coulomb_counter()
{
  _set_bit(LTC4015_REG_CONFIG_BITS, en_qcount);
}
void LTC4015::disable_coulomb_counter()
{
  _clr_bit(LTC4015_REG_CONFIG_BITS, en_qcount);
}
void LTC4015::config(unsigned short setting)
{
  _write_word(LTC4015_REG_CONFIG_BITS, setting);
}

void LTC4015::set_input_current_max(float current)
{
  unsigned short iin = (unsigned short) ((2 * current * _rsnsi) - 1);
  if(iin > 63) {
    return;
  }
  _write_word(LTC4015_REG_ICHARGE_TARGET, iin);
}

void LTC4015::set_input_voltage_min(float voltage)
{
}

void LTC4015::set_charge_current(float current)
{
  unsigned short icharge = (unsigned short) ((current * _rsnsb) - 1);
  if(icharge > 31) {
    return;
  }
  _write_word(LTC4015_REG_ICHARGE_TARGET, icharge);
}

void LTC4015::set_charge_voltage(float voltage)
{
  get_battery_info();
  if(_chemistry == INVALID) {
    return;
  }
  float v_cell = voltage / _cell_count;
  double code;
  if(_chemistry == LEAD_ACID) {
    v_cell -= 2.0;
    code = v_cell * 105.0;
  } else {
    v_cell -= _chemistry == LI_ION ? 3.8125 : 3.4125;
    code = v_cell * 80;
  }
  // Preserve the existing truncation at register boundaries, e.g. 3.4125 V for LiFePO4.
  code = trunc(code);
  if(isfinite(code) && code >= 0 && code < (_chemistry == LEAD_ACID ? 64 : 32)) {
    _write_word(LTC4015_REG_VCHARGE_SETTING, (uint16_t) code);
  }
}

void LTC4015::arm_ship_mode()
{
}

void LTC4015::charger_status()
{
}

void LTC4015::charger_state()
{
}

void LTC4015::charger_limit_alert()
{
}

void LTC4015::get_battery_info()
{
  // Discard any earlier configuration before querying the device.
  _chemistry = INVALID;
  _cell_count = 0;
  _is_programmable = false;
  uint16_t tmp, status;
  if(!try_read_word(LTC4015_REG_CHEM_CELLS, tmp) || !try_read_word(LTC4015_REG_SYSTEM_STATUS, status) ||
     (status & cell_count_error) || !(tmp & 0x0F)) {
    return;
  }
  unsigned char t_chem = (tmp >> chem) & 0x0F;
  if(t_chem < 4) {
    _chemistry = LI_ION;
  } else if(t_chem < 7) {
    _chemistry = LIFEPO4;
  } else if(t_chem < 9) {
    _chemistry = LEAD_ACID;
  } else {
    return;
  }
  _cell_count = tmp & 0x0F;
  _is_programmable = t_chem == 0 || t_chem == 4 || t_chem == 8;
}

float LTC4015::_read_adc(uint8_t sub_address)
{
  uint16_t raw;
  return try_read_word(sub_address, raw) ? (int16_t) raw : NAN;
}

float LTC4015::get_input_voltage()
{
  return _read_adc(LTC4015_REG_VIN) * 0.001648;
}

float LTC4015::get_input_current()
{
  return _rsnsi ? _read_adc(LTC4015_REG_IIN) * 0.00146487 / _rsnsi : NAN;
}

float LTC4015::get_system_voltage()
{
  return _read_adc(LTC4015_REG_VSYS) * 0.001648;
}

float LTC4015::get_battery_voltage()
{
  if(_chemistry == INVALID) {
    get_battery_info();
    if(_chemistry == INVALID) {
      return NAN;
    }
  }
  float v_bat = _read_adc(LTC4015_REG_VBAT) * (_chemistry == LEAD_ACID ? 0.000128176 : 0.0001922);
  return v_bat * _cell_count;
}

float LTC4015::get_charge_current()
{
  return _rsnsb ? _read_adc(LTC4015_REG_IBAT) * 0.00146487 / _rsnsb : NAN;
}

float LTC4015::get_die_temp()
{
  return (_read_adc(LTC4015_REG_DIE_TEMP) - 12010) / 45.6;
}

bool LTC4015::_write_word(uint8_t sub_address, uint16_t word)
{
  Wire.beginTransmission(address);
  if(Wire.write(sub_address) != 1 || Wire.write((uint8_t) word) != 1 ||
     Wire.write((uint8_t) (word >> 8)) != 1) {
    // ESP32 Wire flush() discards queued bytes. Release the lock without sending a partial word.
    Wire.flush();
    Wire.endTransmission();
    ESP_LOGE(_logtag, "Could not queue register 0x%02X", sub_address);
    return false;
  }
  if(Wire.endTransmission() != 0) {
    ESP_LOGE(_logtag, "Could not write register 0x%02X", sub_address);
    return false;
  }
  return true;
}

bool LTC4015::try_read_word(uint8_t sub_address, uint16_t& word)
{
  Wire.beginTransmission(address);
  if(Wire.write(sub_address) != 1) {
    Wire.endTransmission();
    ESP_LOGE(_logtag, "Could not queue register 0x%02X", sub_address);
    return false;
  }
  if(Wire.endTransmission(false) != 0 || Wire.requestFrom(address, (size_t) 2) != 2 ||
     Wire.available() != 2) {
    ESP_LOGE(_logtag, "Could not read register 0x%02X", sub_address);
    return false;
  }
  int lo = Wire.read();
  int hi = Wire.read();
  if(lo < 0 || hi < 0) {
    ESP_LOGE(_logtag, "Incomplete read of register 0x%02X", sub_address);
    return false;
  }
  word = (uint16_t) lo | ((uint16_t) hi << 8);
  return true;
}

unsigned short LTC4015::read_word(unsigned char sub_address)
{
  uint16_t word;
  return try_read_word(sub_address, word) ? word : UINT16_MAX;
}

void LTC4015::_clr_bit(unsigned char sub_address, unsigned short new_word)
{
  uint16_t old_word;
  if(try_read_word(sub_address, old_word)) {
    _write_word(sub_address, old_word & ~new_word);
  }
}

void LTC4015::_set_bit(unsigned char sub_address, unsigned short new_word)
{
  uint16_t old_word;
  if(try_read_word(sub_address, old_word)) {
    _write_word(sub_address, old_word | new_word);
  }
}