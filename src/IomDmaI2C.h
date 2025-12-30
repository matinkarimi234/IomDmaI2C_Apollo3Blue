#pragma once
#include <Arduino.h>

extern "C" {
#include "am_mcu_apollo.h"
}

// SparkFun Apollo3 core uses IOM0_Type for all instances (IOM0/IOM1/...).
// IOM1 is of type IOM0_Type*.
using IomRegs = IOM0_Type;

class IomDmaI2C {
public:
  enum class State : uint8_t { IDLE, RUNNING, DONE, ERR };

  struct Config {
    bool enableInternalPullups;
    Config(bool enPullups = false) : enableInternalPullups(enPullups) {}
  };

  explicit IomDmaI2C(IomRegs* iomRegs, uint32_t iomPowerBitPos);

  // No default {} here to avoid toolchain quirks
  bool begin400k(const Config& cfg);
  bool begin400k() { return begin400k(Config(false)); }

  void softReset();

  bool startWrite(uint8_t addr7, const void* data, uint32_t lenBytes);
  bool startRead (uint8_t addr7, void* data, uint32_t lenBytes);

  // Convenience 1-byte write
  bool startWrite1(uint8_t addr7, uint8_t b0);

  void poll();

  State state() const { return m_state; }
  void clearState() { m_state = State::IDLE; }

  uint32_t intStat() const { return m_iom->INTSTAT; }
  bool isIdleHW() const;

private:
  IomRegs*  m_iom;
  uint32_t  m_powerBitPos;
  Config    m_cfg;
  volatile State m_state;

  static inline uint32_t dmaSramAddr(void* p) {
    uint32_t a = (uint32_t)(uintptr_t)p;
    return 0x10000000UL | (a & 0x0007FFFFUL);
  }

  bool waitIdleUs(uint32_t timeout_us);

  void configPads_8_9_IOM1();
  uint32_t iomErrMask() const;

  bool startDma(bool isRead, uint8_t addr7, uint32_t* pWord, uint32_t lenBytes);
};
