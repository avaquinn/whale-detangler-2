//host test of the real console.cpp: types commands into a fake serial port and checks what they did
//every check must pass; rerun after changing console.cpp, and add new commands to the lists (./run.sh)
#include <cstdio>
#include "console.h"
#include "config.h"
#include "firmware_stub.h"

static const char LOCKED[] = "ERR locked, run 'unlock <passphrase>'\n";
static const char UNLOCK[] = "unlock change-me"; //run.sh sets the passphrase

static int g_checks = 0;
static int g_failures = 0;

static void check(bool ok, const std::string &what) {
  g_checks++;
  if (!ok) g_failures++;
  printf("%s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
}

//run one console line and return what it printed; g_calls then holds only this command's effects
static std::string run(const std::string &line, bool safe = true) {
  Serial.out.clear();
  g_calls.clear();
  for (char c : line + "\n") Serial.in.push_back(c);
  console_poll(safe);
  return Serial.out;
}

static bool has(const std::string &text, const char *part) {
  return text.find(part) != std::string::npos;
}

static bool last_event(EventCode code, uint8_t data0) {
  return !g_events.empty() && g_events.back() == LoggedEvent(code, data0);
}

static void test_gated_while_locked() {
  //odd spacing and incomplete forms must not slip past the gate
  const char *const gated[] = {
    "erase YES", "  erase YES", "erase", "rearm YES", "serial 1", "bridge on", "bridge off",
    "cal set 0 1.0", "cal  set 0 1.0", "cal clear", "  cal   clear", "cal span 100", "cal  span 100",
    "afecal", "afecal x",
    "rec 25 YES", "rec   25 YES", "rec 25", "rec clear YES", "rec  clear  YES", "rec clear", "rec stopx YES"};
  for (const char *cmd : gated) {
    const std::string out = run(cmd);
    check(out == LOCKED && g_calls.empty(), std::string("locked: refused '") + cmd + "'");
  }
}

static void test_open_while_locked() {
  check(has(run("help"), "unlock <passphrase>"), "locked: help mentions unlock");
  run("info");
  check(g_calls == "info ", "locked: info works");
  run("dump");
  check(g_calls == "dump ", "locked: dump works");
  check(run("live on") == "OK\n", "locked: live works");
  check(has(run("stream 1"), "END"), "locked: stream works");
  run("rec");
  check(g_calls == "recstatus ", "locked: rec (status) works");
  run("rec stop");
  check(g_calls == "recstop ", "locked: rec stop works");
  check(has(run("cal zero"), "OK") && g_calls.empty(), "locked: cal zero works and saves nothing");
  run("cal span 100");
  check(g_calls.empty(), "locked: cal span still refused after cal zero");
}

static void test_lockout() {
  g_events.clear();
  check(has(run(UNLOCK, false), "armed") && g_events.empty(), "unlock refused while armed");
  check(!has(run("unlock"), "OK unlocked"), "unlock without a passphrase does nothing");

  const char *const wrong[] = {
    "unlock nope", "unlock change-mex", "unlock change-m", "unlock Change-me", "unlock change-me "};
  static_assert(sizeof(wrong) / sizeof(wrong[0]) == Console::UNLOCK_MAX_FAILS, "one wrong attempt per allowed failure");
  uint8_t fails = 0;
  for (const char *cmd : wrong) {
    const std::string out = run(cmd);
    check(has(out, "wrong") && last_event(EventCode::CONSOLE_UNLOCK_FAIL, ++fails),
          std::string("wrong attempt logged: '") + cmd + "'");
  }

  const size_t logged = g_events.size();
  check(has(run(UNLOCK), "too many") && g_events.size() == logged, "lockout refuses the right passphrase, logs nothing");
  g_fake_ms += Console::UNLOCK_LOCKOUT_MS - 1;
  check(has(run(UNLOCK), "too many"), "lockout still active 1 ms before it ends");
  check(run("erase YES") == LOCKED && g_calls.empty(), "erase still refused during the lockout");
  g_fake_ms += 1;
  check(has(run("unlock bad"), "wrong"), "attempts accepted again after the lockout");
  check(has(run(UNLOCK), "too many"), "one more wrong attempt restarts the lockout");

  for (int i = 0; i < 300; i++) {
    g_fake_ms += Console::UNLOCK_LOCKOUT_MS;
    run("unlock bad");
  }
  check(last_event(EventCode::CONSOLE_UNLOCK_FAIL, 255), "failure count stops at 255");
  check(has(run(UNLOCK), "too many"), "lockout survives 300 failures");

  g_fake_ms = 0xFFFFFFF0u; //just before millis() wraps
  run("unlock bad");
  g_fake_ms += 1000;
  check(has(run(UNLOCK), "too many"), "lockout survives millis() wrapping");
  g_fake_ms += Console::UNLOCK_LOCKOUT_MS - 1000;
  check(run(UNLOCK) == "OK unlocked\n" && last_event(EventCode::CONSOLE_UNLOCKED, 255), "right passphrase unlocks and is logged");
}

static void test_unlocked() {
  struct Case { const char *cmd; const char *calls; };
  const Case cases[] = {
    {"erase YES", "erase "}, {"rearm YES", "rearm "}, {"serial 1", "serial "}, {"bridge off", "power bridge "},
    {"cal set 0 1.0", "cal "}, {"cal clear", "cal "}, {"cal span 100", "cal "}, {"afecal", "afecal "},
    {"rec 25 YES", "recstart recstatus "}, {"rec clear YES", "erase "}, {"rec stop", "recstop "}, {"rec", "recstatus "}};
  for (const Case &c : cases) {
    run(c.cmd);
    check(g_calls == c.calls, std::string("unlocked: runs '") + c.cmd + "'");
  }

  for (const char *cmd : {"erase", "rec 25", "rec clear", "rec 0 YES", "rec 51 YES"}) {
    run(cmd);
    check(g_calls.empty(), std::string("unlocked: still rejects '") + cmd + "'");
  }
  for (const char *cmd : {"erase YES", "rec clear YES", "rec 25 YES", "cal span 100", "afecal"}) {
    run(cmd, false);
    check(g_calls.empty(), std::string("unlocked but armed: refused '") + cmd + "'");
  }
}

int main() { //order matters: the console starts locked and stays unlocked once opened
  test_gated_while_locked();
  test_open_while_locked();
  test_lockout();
  test_unlocked();
  printf("%d checks, %d failed\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
