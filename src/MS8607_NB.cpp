#include "MS8607_NB.h"

MS8607_NB::MS8607_NB(IomDmaI2C& bus) : m_bus(bus) {}
constexpr uint32_t MS8607_NB::psensor_conversion_time_ms[6];
void MS8607_NB::begin() {
  m_bus.clearState();
  m_state = State::INIT_PT_RESET_TX;
  setDeadline(1);
}

void MS8607_NB::goError() {
  m_state = State::ERROR_RECOVER;
  m_bus.clearState();
}

bool MS8607_NB::psensor_crc_check(uint16_t* n_prom, uint8_t crc) {
  uint8_t cnt, n_bit;
  uint16_t n_rem, crc_read;

  n_rem = 0x00;
  crc_read = n_prom[0];
  n_prom[7] = 0;
  n_prom[0] = (0x0FFF & (n_prom[0]));

  for (cnt = 0; cnt < 16; cnt++) {
    if (cnt & 1) n_rem ^= (n_prom[cnt >> 1] & 0x00FF);
    else         n_rem ^= (n_prom[cnt >> 1] >> 8);

    for (n_bit = 8; n_bit > 0; n_bit--) {
      if (n_rem & 0x8000) n_rem = (n_rem << 1) ^ 0x3000;
      else                n_rem = (n_rem << 1);
    }
  }

  n_rem >>= 12;
  n_prom[0] = crc_read;
  return (n_rem == crc);
}

bool MS8607_NB::hsensor_crc_check(uint16_t value, uint8_t crc) {
  uint32_t polynom = 0x988000;
  uint32_t msb     = 0x800000;
  uint32_t mask    = 0xFF8000;
  uint32_t result  = ((uint32_t)value) << 8;

  while (msb != 0x80) {
    if (result & msb)
      result = ((result ^ polynom) & mask) | (result & ~mask);
    msb >>= 1;
    mask >>= 1;
    polynom >>= 1;
  }
  return ((uint8_t)result == crc);
}

void MS8607_NB::compute_PT(uint32_t adc_temperature, uint32_t adc_pressure, float& T_C, float& P_mbar) const {
  int32_t dT, TEMP;
  int64_t OFF, SENS, P, T2, OFF2, SENS2;

  dT = (int32_t)adc_temperature - ((int32_t)m_cal.eeprom[5] << 8);
  TEMP = 2000 + (((int64_t)dT * (int64_t)m_cal.eeprom[6]) >> 23);

  if (TEMP < 2000) {
    T2   = (3 * ((int64_t)dT * (int64_t)dT)) >> 33;
    OFF2 = 61 * ((int64_t)TEMP - 2000) * ((int64_t)TEMP - 2000) / 16;
    SENS2= 29 * ((int64_t)TEMP - 2000) * ((int64_t)TEMP - 2000) / 16;
    if (TEMP < -1500) {
      OFF2  += 17 * ((int64_t)TEMP + 1500) * ((int64_t)TEMP + 1500);
      SENS2 += 9  * ((int64_t)TEMP + 1500) * ((int64_t)TEMP + 1500);
    }
  } else {
    T2 = (5 * ((int64_t)dT * (int64_t)dT)) >> 38;
    OFF2 = 0;
    SENS2 = 0;
  }

  OFF = ((int64_t)m_cal.eeprom[2] << 17) + (((int64_t)m_cal.eeprom[4] * dT) >> 6);
  OFF -= OFF2;

  SENS = ((int64_t)m_cal.eeprom[1] << 16) + (((int64_t)m_cal.eeprom[3] * dT) >> 7);
  SENS -= SENS2;

  P = (((((int64_t)adc_pressure) * SENS) >> 21) - OFF) >> 15;

  T_C    = ((float)TEMP - (float)T2) / 100.0f;
  P_mbar = ((float)P) / 100.0f;
}

float MS8607_NB::compute_RH(uint16_t adc_rh, float T_C) const {
  float rh = (float)adc_rh * HUMIDITY_COEFF_MUL / 65536.0f + HUMIDITY_COEFF_ADD;
  rh = rh + (25.0f - T_C) * HSENSOR_TEMPERATURE_COEFFICIENT;

  if (rh < 0) rh = 0;
  if (rh > 100) rh = 100;
  return rh;
}

bool MS8607_NB::service() {
  // Always poll bus
  m_bus.poll();

  if (m_bus.state() == IomDmaI2C::State::ERR) {
    goError();
  }

  switch (m_state) {
    case State::INIT_PT_RESET_TX:
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = PSENSOR_RESET_COMMAND;
      if (!m_bus.startWrite(PSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::INIT_PT_RESET_WAIT;
      setDeadline(5);
      break;

    case State::INIT_PT_RESET_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      if (!due()) return false;
      m_bus.clearState();
      m_promIndex = 0;
      m_state = State::INIT_PROM_CMD_TX;
      break;

    case State::INIT_PROM_CMD_TX: {
      uint8_t cmd = (uint8_t)(PROM_READ_BASE + (m_promIndex * 2));
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = cmd;
      if (!m_bus.startWrite(PSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::INIT_PROM_CMD_WAIT;
    } break;

    case State::INIT_PROM_CMD_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::INIT_PROM_RX_START;
      break;

    case State::INIT_PROM_RX_START:
      m_bus.clearState();
      m_rx.w = 0;
      if (!m_bus.startRead(PSENSOR_ADDR, &m_rx.w, 2)) { goError(); break; }
      m_state = State::INIT_PROM_RX_WAIT;
      break;

    case State::INIT_PROM_RX_WAIT: {
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();

      uint16_t w = ((uint16_t)m_rx.b[0] << 8) | m_rx.b[1];
      m_cal.eeprom[m_promIndex] = w;
      m_promIndex++;

      if (m_promIndex < 7) {
        m_state = State::INIT_PROM_CMD_TX;
      } else {
        uint8_t crc = (m_cal.eeprom[0] & 0xF000) >> 12;
        m_cal.ok = psensor_crc_check(m_cal.eeprom, crc);
        m_reading.promCrcOk = m_cal.ok;
        m_state = State::INIT_H_RESET_TX;
      }
    } break;

    case State::INIT_H_RESET_TX:
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = HSENSOR_RESET_COMMAND;
      if (!m_bus.startWrite(HSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::INIT_H_RESET_WAIT;
      break;

    case State::INIT_H_RESET_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::INIT_H_RESET_DELAY;
      setDeadline(HSENSOR_RESET_TIME_MS);
      break;

    case State::INIT_H_RESET_DELAY:
      if (!due()) return false;
      m_state = State::RUN_T_CONV_TX;
      break;

    // ---- Temperature conversion ----
    case State::RUN_T_CONV_TX: {
      uint8_t cmd = (uint8_t)(PSENSOR_START_TEMPERATURE_ADC_CONVERSION | ((uint8_t)m_osr * 2));
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = cmd;
      if (!m_bus.startWrite(PSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::RUN_T_CONV_WAIT_TX;
    } break;

    case State::RUN_T_CONV_WAIT_TX:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::RUN_T_CONV_DELAY;
      setDeadline(psensor_conversion_time_ms[(uint8_t)m_osr] + 2);
      break;

    case State::RUN_T_CONV_DELAY:
      if (!due()) return false;
      m_state = State::RUN_ADC_CMD_T_TX;
      break;

    case State::RUN_ADC_CMD_T_TX:
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = PSENSOR_READ_ADC;
      if (!m_bus.startWrite(PSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::RUN_ADC_CMD_T_WAIT;
      break;

    case State::RUN_ADC_CMD_T_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::RUN_ADC_RX_T_START;
      break;

    case State::RUN_ADC_RX_T_START:
      m_bus.clearState();
      m_rx.w = 0;
      if (!m_bus.startRead(PSENSOR_ADDR, &m_rx.w, 3)) { goError(); break; }
      m_state = State::RUN_ADC_RX_T_WAIT;
      break;

    case State::RUN_ADC_RX_T_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_adcTemp = ((uint32_t)m_rx.b[0] << 16) | ((uint32_t)m_rx.b[1] << 8) | m_rx.b[2];
      m_state = State::RUN_P_CONV_TX;
      break;

    // ---- Pressure conversion ----
    case State::RUN_P_CONV_TX: {
      uint8_t cmd = (uint8_t)(PSENSOR_START_PRESSURE_ADC_CONVERSION | ((uint8_t)m_osr * 2));
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = cmd;
      if (!m_bus.startWrite(PSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::RUN_P_CONV_WAIT_TX;
    } break;

    case State::RUN_P_CONV_WAIT_TX:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::RUN_P_CONV_DELAY;
      setDeadline(psensor_conversion_time_ms[(uint8_t)m_osr] + 2);
      break;

    case State::RUN_P_CONV_DELAY:
      if (!due()) return false;
      m_state = State::RUN_ADC_CMD_P_TX;
      break;

    case State::RUN_ADC_CMD_P_TX:
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = PSENSOR_READ_ADC;
      if (!m_bus.startWrite(PSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::RUN_ADC_CMD_P_WAIT;
      break;

    case State::RUN_ADC_CMD_P_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::RUN_ADC_RX_P_START;
      break;

    case State::RUN_ADC_RX_P_START:
      m_bus.clearState();
      m_rx.w = 0;
      if (!m_bus.startRead(PSENSOR_ADDR, &m_rx.w, 3)) { goError(); break; }
      m_state = State::RUN_ADC_RX_P_WAIT;
      break;

    case State::RUN_ADC_RX_P_WAIT:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_adcPress = ((uint32_t)m_rx.b[0] << 16) | ((uint32_t)m_rx.b[1] << 8) | m_rx.b[2];
      m_state = State::RUN_H_CMD_TX;
      break;

    // ---- Humidity conversion (no hold) ----
    case State::RUN_H_CMD_TX:
      m_bus.clearState();
      m_tx.w = 0; m_tx.b[0] = HSENSOR_READ_HUMIDITY_WO_HOLD_COMMAND;
      if (!m_bus.startWrite(HSENSOR_ADDR, &m_tx.w, 1)) { goError(); break; }
      m_state = State::RUN_H_CMD_WAIT_TX;
      break;

    case State::RUN_H_CMD_WAIT_TX:
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();
      m_state = State::RUN_H_DELAY;
      setDeadline(HSENSOR_CONVERSION_TIME_MS + 2);
      break;

    case State::RUN_H_DELAY:
      if (!due()) return false;
      m_state = State::RUN_H_RX_START;
      break;

    case State::RUN_H_RX_START:
      m_bus.clearState();
      m_rx.w = 0;
      if (!m_bus.startRead(HSENSOR_ADDR, &m_rx.w, 3)) { goError(); break; }
      m_state = State::RUN_H_RX_WAIT;
      break;

    case State::RUN_H_RX_WAIT: {
      if (m_bus.state() == IomDmaI2C::State::RUNNING) return false;
      if (m_bus.state() != IomDmaI2C::State::DONE)    return false;
      m_bus.clearState();

      m_adcRh = ((uint16_t)m_rx.b[0] << 8) | m_rx.b[1];
      uint8_t crc = m_rx.b[2];
      m_reading.humidityCrcOk = hsensor_crc_check(m_adcRh, crc);

      float T_C=0, P_mbar=0;
      compute_PT(m_adcTemp, m_adcPress, T_C, P_mbar);
      float RH = compute_RH(m_adcRh, T_C);

      m_reading.T_C = T_C;
      m_reading.P_mbar = P_mbar;
      m_reading.RH = RH;

      m_state = State::RUN_READY;
    } break;

    case State::RUN_READY:
      // One-shot “new data ready” return
      m_state = State::RUN_PERIOD_WAIT;
      setDeadline(m_periodMs);
      return true;

    case State::RUN_PERIOD_WAIT:
      if (!due()) return false;
      m_state = State::RUN_T_CONV_TX;
      break;

    case State::ERROR_RECOVER:
      m_bus.softReset();
      m_bus.clearState();
      m_state = State::INIT_PT_RESET_TX;
      setDeadline(10);
      break;
  }

  return false;
}
