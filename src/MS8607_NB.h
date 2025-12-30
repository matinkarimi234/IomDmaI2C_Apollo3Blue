#pragma once
#include <Arduino.h>
#include "IomDmaI2C.h"

class MS8607_NB {
public:
  // 7-bit addresses
  static constexpr uint8_t PSENSOR_ADDR = 0x76;
  static constexpr uint8_t HSENSOR_ADDR = 0x40;

  enum class PsensorOSR : uint8_t { OSR_256=0, OSR_512, OSR_1024, OSR_2048, OSR_4096, OSR_8192 };

  struct Reading {
    float T_C = NAN;
    float P_mbar = NAN;
    float RH = NAN;
    bool promCrcOk = false;
    bool humidityCrcOk = true;
  };

  // Non-blocking driver states
  enum class State : uint8_t {
    INIT_PT_RESET_TX, INIT_PT_RESET_WAIT,
    INIT_PROM_CMD_TX, INIT_PROM_CMD_WAIT,
    INIT_PROM_RX_START, INIT_PROM_RX_WAIT,
    INIT_H_RESET_TX, INIT_H_RESET_WAIT, INIT_H_RESET_DELAY,

    RUN_T_CONV_TX, RUN_T_CONV_WAIT_TX, RUN_T_CONV_DELAY,
    RUN_ADC_CMD_T_TX, RUN_ADC_CMD_T_WAIT, RUN_ADC_RX_T_START, RUN_ADC_RX_T_WAIT,

    RUN_P_CONV_TX, RUN_P_CONV_WAIT_TX, RUN_P_CONV_DELAY,
    RUN_ADC_CMD_P_TX, RUN_ADC_CMD_P_WAIT, RUN_ADC_RX_P_START, RUN_ADC_RX_P_WAIT,

    RUN_H_CMD_TX, RUN_H_CMD_WAIT_TX, RUN_H_DELAY, RUN_H_RX_START, RUN_H_RX_WAIT,

    RUN_READY, RUN_PERIOD_WAIT,

    ERROR_RECOVER
  };

  explicit MS8607_NB(IomDmaI2C& bus);

  void setOSR(PsensorOSR osr) { m_osr = osr; }
  void setPeriodMs(uint32_t periodMs) { m_periodMs = periodMs; }

  // Call once
  void begin();

  // Call frequently from loop(); returns true when a new reading is ready (once per period).
  bool service();

  const Reading& latest() const { return m_reading; }
  State state() const { return m_state; }

private:
  IomDmaI2C& m_bus;

  // Commands
  static constexpr uint8_t PSENSOR_RESET_COMMAND = 0x1E;
  static constexpr uint8_t PSENSOR_READ_ADC      = 0x00;
  static constexpr uint8_t PSENSOR_START_PRESSURE_ADC_CONVERSION    = 0x40;
  static constexpr uint8_t PSENSOR_START_TEMPERATURE_ADC_CONVERSION = 0x50;
  static constexpr uint8_t PROM_READ_BASE = 0xA0;

  static constexpr uint8_t HSENSOR_RESET_COMMAND                 = 0xFE;
  static constexpr uint8_t HSENSOR_READ_HUMIDITY_WO_HOLD_COMMAND = 0xF5;

  static constexpr uint32_t HSENSOR_RESET_TIME_MS      = 15;
  static constexpr uint32_t HSENSOR_CONVERSION_TIME_MS = 16;

  static constexpr float HUMIDITY_COEFF_MUL = 125.0f;
  static constexpr float HUMIDITY_COEFF_ADD = -6.0f;
  static constexpr float HSENSOR_TEMPERATURE_COEFFICIENT = -0.15f;

  static constexpr uint32_t psensor_conversion_time_ms[6] = { 1, 2, 3, 5, 9, 18 };

  struct Cal {
    uint16_t eeprom[8]{};
    bool ok = false;
  } m_cal;

  // DMA word buffers (4 bytes) used exactly like your sketch
  union Buf32 { uint32_t w; uint8_t b[4]; };
  alignas(4) Buf32 m_tx{};
  alignas(4) Buf32 m_rx{};

  State m_state = State::INIT_PT_RESET_TX;
  uint32_t m_deadline = 0;
  uint8_t  m_promIndex = 0;

  PsensorOSR m_osr = PsensorOSR::OSR_8192;
  uint32_t   m_periodMs = 1000;

  uint32_t m_adcTemp = 0;
  uint32_t m_adcPress = 0;
  uint16_t m_adcRh = 0;

  Reading m_reading{};

  inline void setDeadline(uint32_t msFromNow) { m_deadline = millis() + msFromNow; }
  inline bool due() const { return (int32_t)(millis() - m_deadline) >= 0; }

  void goError();

  // CRC + compute routines
  static bool psensor_crc_check(uint16_t* n_prom, uint8_t crc);
  static bool hsensor_crc_check(uint16_t value, uint8_t crc);

  void compute_PT(uint32_t adc_temperature, uint32_t adc_pressure, float& T_C, float& P_mbar) const;
  float compute_RH(uint16_t adc_rh, float T_C) const;
};
