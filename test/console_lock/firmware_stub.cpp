//stand-ins for the modules console.cpp calls; each one with an effect records its name in g_calls
#include "firmware_stub.h"
#include "logger.h"
#include "pressure.h"
#include "ADXL.h"

uint32_t g_fake_ms = 0;
FakeSerial Serial;
std::string g_calls;
std::vector<LoggedEvent> g_events;

static bool called(const char *name) {
  g_calls += name;
  g_calls += ' ';
  return true;
}

bool logger_logEvent(uint32_t, EventCode code, uint8_t data0, uint16_t) {
  g_events.push_back({code, data0});
  return true;
}
bool logger_erase() { return called("erase"); }
bool logger_setFired(bool) { return called("rearm"); }
bool logger_setCal(const PressureCal &) { return called("cal"); }
bool logger_setSerial(const char *) { return called("serial"); }
bool logger_setBridgeEnabled(bool) { return called("bridge"); }
bool logger_bridgeEnabled() { return true; }
bool logger_recStart(uint8_t) { return called("recstart"); }
bool logger_recStop() { return called("recstop"); }
void logger_printRecStatus(Print &) { called("recstatus"); }
void logger_dump(Print &) { called("dump"); }
void logger_printInfo(Print &) { called("info"); }

PressureResult pressure_read_raw(int32_t &raw) {
  static int32_t next = 0;
  next += 100; //keeps rising, so "cal span" sees a big enough span after "cal zero"
  raw = next;
  return PressureResult::OK;
}
bool pressure_toDepthCm(int32_t, int16_t &) { return false; }
void pressure_setCal(const PressureCal &) {}
const PressureCal &pressure_getCal() {
  static const PressureCal cal = {};
  return cal;
}
void pressure_setEnabled(bool) { called("power"); }
bool pressure_calibrate_afe() { return called("afecal"); }
bool adxl_read_temp(int16_t &) { return true; }
