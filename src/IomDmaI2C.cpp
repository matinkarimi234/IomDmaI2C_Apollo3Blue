#include "IomDmaI2C.h"

IomDmaI2C::IomDmaI2C(IomRegs* iomRegs, uint32_t iomPowerBitPos)
: m_iom(iomRegs),
  m_powerBitPos(iomPowerBitPos),
  m_cfg(false),
  m_state(State::IDLE)
{}

bool IomDmaI2C::isIdleHW() const {
  return (m_iom->STATUS_b.IDLEST == 1) && (m_iom->STATUS_b.CMDACT == 0);
}

bool IomDmaI2C::waitIdleUs(uint32_t timeout_us) {
  uint32_t t0 = micros();
  while (!isIdleHW()) {
    if ((uint32_t)(micros() - t0) > timeout_us) return false;
  }
  return true;
}

uint32_t IomDmaI2C::iomErrMask() const {
  uint32_t m = 0;
#ifdef IOM0_INTSTAT_NAK_Msk
  m |= IOM0_INTSTAT_NAK_Msk;
#endif
#ifdef IOM0_INTSTAT_ARB_Msk
  m |= IOM0_INTSTAT_ARB_Msk;
#endif
#ifdef IOM0_INTSTAT_DERR_Msk
  m |= IOM0_INTSTAT_DERR_Msk;
#endif
#ifdef IOM0_INTSTAT_IACC_Msk
  m |= IOM0_INTSTAT_IACC_Msk;
#endif
#ifdef IOM0_INTSTAT_BERR_Msk
  m |= IOM0_INTSTAT_BERR_Msk;
#endif
  return m;
}

void IomDmaI2C::softReset() {
  m_iom->MI2CCFG_b.MI2CRST = 1;
  delayMicroseconds(10);
  m_iom->MI2CCFG_b.MI2CRST = 0;

  m_iom->FIFOCTRL_b.FIFORSTN = 0;
  m_iom->FIFOCTRL_b.FIFORSTN = 1;

  m_iom->INTCLR = 0xFFFFFFFF;
}

void IomDmaI2C::configPads_8_9_IOM1() {
  GPIO->PADKEY = 0x73;

  GPIO->PADREGC_b.PAD8FNCSEL = GPIO_PADREGC_PAD8FNCSEL_M1SCL;
  GPIO->PADREGC_b.PAD9FNCSEL = GPIO_PADREGC_PAD9FNCSEL_M1SDAWIR3;

  GPIO->CFGB_b.GPIO8OUTCFG = GPIO_CFGB_GPIO8OUTCFG_OD;
  GPIO->CFGB_b.GPIO9OUTCFG = GPIO_CFGB_GPIO9OUTCFG_OD;

  GPIO->PADREGC_b.PAD8INPEN = 1;
  GPIO->PADREGC_b.PAD9INPEN = 1;

  if (m_cfg.enableInternalPullups) {
    GPIO->PADREGC_b.PAD8RSEL = GPIO_PADREGC_PAD8RSEL_PULL1_5K;
    GPIO->PADREGC_b.PAD8PULL = 1;
    GPIO->PADREGC_b.PAD9RSEL = GPIO_PADREGC_PAD9RSEL_PULL1_5K;
    GPIO->PADREGC_b.PAD9PULL = 1;
  } else {
    GPIO->PADREGC_b.PAD8PULL = 0;
    GPIO->PADREGC_b.PAD9PULL = 0;
  }

  GPIO->PADKEY = 0;
}

bool IomDmaI2C::begin400k(const Config& cfg) {
  m_cfg = cfg;

  // Power cycle IOM1 domain
  PWRCTRL->DEVPWREN &= ~(1UL << m_powerBitPos);
  PWRCTRL->DEVPWREN |=  (1UL << m_powerBitPos);

  uint32_t t0 = millis();
  while (PWRCTRL->DEVPWRSTATUS_b.HCPB == 0) {
    if ((millis() - t0) > 50) return false;
  }

  configPads_8_9_IOM1();

  m_iom->SUBMODCTRL_b.SMOD0EN = 0;
  m_iom->SUBMODCTRL_b.SMOD1EN = 0;

  // Your known-good ~400kHz clock config
  uint32_t clkcfg = 0;
  clkcfg  = (2UL << IOM0_CLKCFG_FSEL_Pos);
  clkcfg |= (1UL << IOM0_CLKCFG_DIVEN_Pos);
  clkcfg |= (0x1DUL << IOM0_CLKCFG_TOTPER_Pos);
  clkcfg |= (0x0EUL << IOM0_CLKCFG_LOWPER_Pos);
  clkcfg |= (1UL << IOM0_CLKCFG_IOCLKEN_Pos);
  m_iom->CLKCFG = clkcfg;

  m_iom->MI2CCFG = 0;
  m_iom->MI2CCFG_b.SMPCNT   = 15;
  m_iom->MI2CCFG_b.SDAENDLY = 15;
  m_iom->MI2CCFG_b.SCLENDLY = 2;
  m_iom->MI2CCFG_b.MI2CRST  = 0;
  m_iom->MI2CCFG_b.ADDRSZ   = 0;

  m_iom->MSPICFG = 0;

  m_iom->FIFOTHR = _VAL2FLD(IOM0_FIFOTHR_FIFOWTHR, 8) | _VAL2FLD(IOM0_FIFOTHR_FIFORTHR, 8);
  m_iom->FIFOCTRL_b.FIFORSTN = 0;
  m_iom->FIFOCTRL_b.FIFORSTN = 1;

  // Enable I2C master submodule (SMOD0 or SMOD1 depending on silicon config)
  if (m_iom->SUBMODCTRL_b.SMOD0TYPE == IOM0_SUBMODCTRL_SMOD0TYPE_I2C_MASTER) {
    m_iom->SUBMODCTRL_b.SMOD1EN = 0;
    m_iom->SUBMODCTRL_b.SMOD0EN = 1;
  } else {
    m_iom->SUBMODCTRL_b.SMOD0EN = 0;
    m_iom->SUBMODCTRL_b.SMOD1EN = 1;
  }

  m_iom->INTCLR = 0xFFFFFFFF;
  m_state = State::IDLE;
  return true;
}

bool IomDmaI2C::startDma(bool isRead, uint8_t addr7, uint32_t* pWord, uint32_t lenBytes) {
  if (m_state == State::RUNNING) return false;

  if (!waitIdleUs(2000)) {
    m_state = State::ERR;
    return false;
  }

  m_iom->INTCLR = 0xFFFFFFFF;
  m_iom->DEVCFG_b.DEVADDR = addr7;

  m_iom->DMACFG_b.DMAEN = 0;

  if (lenBytes > 4095) lenBytes = 4095;
  m_iom->DMATOTCOUNT = lenBytes;
  m_iom->DMATARGADDR = dmaSramAddr(pWord);

  m_iom->DMATRIGEN_b.DCMDCMPEN = 1;
  m_iom->DMATRIGEN_b.DTHREN    = 1;

  uint32_t cmd = 0;
  if (isRead) {
    cmd |= _VAL2FLD(IOM0_CMD_CMD, 2); // READ
    m_iom->DMACFG_b.DMADIR = 0;       // periph -> mem
  } else {
    cmd |= _VAL2FLD(IOM0_CMD_CMD, 1); // WRITE
    m_iom->DMACFG_b.DMADIR = 1;       // mem -> periph
  }

  cmd |= _VAL2FLD(IOM0_CMD_TSIZE, lenBytes);

  m_iom->DMACFG_b.DMAEN = 1;
  m_iom->CMD = cmd;

  m_state = State::RUNNING;
  return true;
}

bool IomDmaI2C::startWrite(uint8_t addr7, const void* data, uint32_t lenBytes) {
  return startDma(false, addr7, (uint32_t*)data, lenBytes);
}

bool IomDmaI2C::startRead(uint8_t addr7, void* data, uint32_t lenBytes) {
  return startDma(true, addr7, (uint32_t*)data, lenBytes);
}

bool IomDmaI2C::startWrite1(uint8_t addr7, uint8_t b0) {
  alignas(4) static uint32_t word;
  word = 0;
  ((uint8_t*)&word)[0] = b0;
  return startDma(false, addr7, &word, 1);
}

void IomDmaI2C::poll() {
  if (m_state != State::RUNNING) return;

  uint32_t is = m_iom->INTSTAT;
  if (is & iomErrMask()) {
    m_state = State::ERR;
    return;
  }

  if ((m_iom->DMATOTCOUNT == 0) && isIdleHW()) {
    m_state = State::DONE;
  }
}
