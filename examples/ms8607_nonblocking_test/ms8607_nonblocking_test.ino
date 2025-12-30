#include <Arduino.h>
#include "IomDmaI2C.h"
#include "MS8607_NB.h"

static constexpr uint32_t BAUD = 115200;

IomDmaI2C bus(IOM1, PWRCTRL_DEVPWREN_PWRIOM1_Pos);
MS8607_NB pht(bus);

void setup() {
  Serial.begin(BAUD);
  delay(200);

  Serial.println();
  Serial.println("Apollo3 IOM1 MS8607 PHT (DMA, non-blocking, NO Wire) pins 8/9");
  Serial.println("I2C freq = 400000 (direct-reg)");

  IomDmaI2C::Config cfg;
  cfg.enableInternalPullups = false; // usually must be false on Qwiic
  if (!bus.begin400k(cfg)) {
    Serial.println("[cfg] IOM1 config failed (power domain?)");
    while (1) delay(1000);
  }

  pht.setOSR(MS8607_NB::PsensorOSR::OSR_8192);
  pht.setPeriodMs(1000); // 1 Hz print

  pht.begin();
}

void loop() {
  if (pht.service()) {
    const auto& r = pht.latest();
    Serial.print("[PHT] P=");
    Serial.print(r.P_mbar, 2);
    Serial.print(" mbar  T=");
    Serial.print(r.T_C, 2);
    Serial.print(" C  H=");
    Serial.print(r.RH, 2);
    Serial.print(" %");

    Serial.print("  PROM_CRC=");
    Serial.print(r.promCrcOk ? "OK" : "FAIL");
    Serial.print("  RH_CRC=");
    Serial.println(r.humidityCrcOk ? "OK" : "FAIL");
  }

  // CPU free here for GNSS, UART, other tasks.
}
