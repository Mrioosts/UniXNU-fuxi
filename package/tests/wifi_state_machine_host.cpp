// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for WifiStateMachine.h (Round 1 Wi-Fi control-plane standardization).
// Build & run:
//   c++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -Ipackage package/tests/wifi_state_machine_host.cpp -o /tmp/wifi_sm_test && /tmp/wifi_sm_test
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include "WifiStateMachine.h"

static int gChecks = 0;
#define CHECK(cond) do { \
  ++gChecks; \
  if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    std::exit(1); \
  } \
} while (0)

static void test_initial_and_cached_scan() {
  WifiControlState s;
  WifiActions a;
  wifi_sm_init(&s, false);
  CHECK(s.radio == WIFI_RADIO_ON);
  CHECK(s.scan == WIFI_SCAN_IDLE);
  CHECK(s.link == WIFI_LINK_IDLE);
  CHECK(s.power_gen == 1);
  CHECK(wifi_sm_radio_reported_on(&s, false));
  CHECK(!wifi_sm_radio_reported_on(&s, true));
  CHECK(wifi_sm_link_visible(&s));

  // Type 3 cached scan with 0 fresh BSS must still schedule 20 ms completion.
  bool goOnAir = true, merged = true;
  CHECK(wifi_sm_scan_begin(&s, true, false, false, false, nullptr, 0, 1000, &a, &goOnAir, &merged) == 0);
  CHECK(!goOnAir && !merged);
  CHECK(s.scan == WIFI_SCAN_CACHED);
  CHECK((a.bits & (WIFI_ACT_CANCEL_CACHED_TIMER | WIFI_ACT_SCHED_CACHED_TIMER)) ==
        (WIFI_ACT_CANCEL_CACHED_TIMER | WIFI_ACT_SCHED_CACHED_TIMER));
  CHECK(a.cached_delay_ms == 20);
  const uint64_t tok1 = a.cached_token;
  CHECK(tok1 != 0);

  // Wrong token is dropped without posting scan-done.
  wifi_sm_on_cached_scan_timer(&s, tok1 + 1, &a);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.scan == WIFI_SCAN_CACHED);
  CHECK(s.stale_scan_dropped == 1);

  // Matching token completes cleanly.
  wifi_sm_on_cached_scan_timer(&s, tok1, &a);
  CHECK(a.bits == WIFI_ACT_POST_SCAN_DONE);
  CHECK(s.scan == WIFI_SCAN_IDLE);

  // Duplicate timer firing is dropped.
  wifi_sm_on_cached_scan_timer(&s, tok1, &a);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.stale_scan_dropped == 2);
}

static void test_on_air_scan_and_power_generation_isolation() {
  WifiControlState s;
  WifiActions a;
  wifi_sm_init(&s, false);

  const uint32_t chans[2] = {2412, 5180};
  bool goOnAir = false, merged = false;
  CHECK(wifi_sm_scan_begin(&s, false, false, false, false, chans, 2, 5000, &a, &goOnAir, &merged) == 0);
  CHECK(goOnAir && !merged);
  CHECK(s.scan == WIFI_SCAN_ON_AIR);
  wifi_sm_scan_on_air_result(&s, 0, merged, chans, 2, 5000);

  // Type 3 cached scan during on-air scan does not disturb on-air scan.
  s.scan_cursor = 7;
  CHECK(wifi_sm_scan_begin(&s, true, false, false, true, nullptr, 0, 5100, &a, &goOnAir, &merged) == 0);
  CHECK(!goOnAir);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.scan == WIFI_SCAN_ON_AIR);
  CHECK(s.scan_cursor == 0);

  // Power OFF mid-scan aborts scan (posting scan-done once) and bumps power_gen.
  bool needDisc = true;
  wifi_sm_power_begin(&s, false, false, 5200, &a, &needDisc);
  CHECK(!needDisc);
  CHECK(s.radio == WIFI_RADIO_POWERING_OFF);
  CHECK(s.scan == WIFI_SCAN_IDLE);
  CHECK((a.bits & WIFI_ACT_POST_SCAN_DONE) != 0);
  CHECK((a.bits & WIFI_ACT_POST_IF_LINK_DOWN) != 0);
  CHECK((a.bits & WIFI_ACT_POST_LINK_DOWN) == 0);
  wifi_sm_power_finish(&s, false, &a);
  CHECK(s.radio == WIFI_RADIO_OFF);
  CHECK(a.bits == WIFI_ACT_POST_POWER);

  // Scan while OFF returns -1 (ENETDOWN).
  CHECK(wifi_sm_scan_begin(&s, false, false, false, false, nullptr, 0, 5300, &a, &goOnAir, &merged) == -1);
  // Late hardware scan-done while OFF is dropped.
  wifi_sm_on_hw_scan_done(&s, &a);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.stale_scan_dropped == 1);

  // Power ON -> pre-power-off BSS age is stale; stale hw scan-done still dropped.
  wifi_sm_power_begin(&s, true, false, 6000, &a, &needDisc);
  CHECK(s.radio == WIFI_RADIO_POWERING_ON);
  wifi_sm_power_finish(&s, true, &a);
  CHECK(s.radio == WIFI_RADIO_ON);
  CHECK(a.bits == WIFI_ACT_POST_POWER);
  CHECK(wifi_sm_is_bss_stale(&s, 2000, 6100));   // heard before power-on clear at 6000
  CHECK(!wifi_sm_is_bss_stale(&s, 50, 6100));    // heard after power-on clear

  wifi_sm_on_hw_scan_done(&s, &a);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.stale_scan_dropped == 2);

  // Fresh on-air scan completes cleanly, and failure rolls back cleanly.
  CHECK(wifi_sm_scan_begin(&s, false, false, false, false, chans, 2, 6200, &a, &goOnAir, &merged) == 0);
  CHECK(goOnAir && !merged);
  wifi_sm_scan_on_air_result(&s, -1, merged, chans, 2, 6200);
  CHECK(s.scan == WIFI_SCAN_IDLE);

  CHECK(wifi_sm_scan_begin(&s, false, false, false, false, chans, 2, 6300, &a, &goOnAir, &merged) == 0);
  wifi_sm_scan_on_air_result(&s, 0, merged, chans, 2, 6300);
  wifi_sm_on_hw_scan_done(&s, &a);
  CHECK(a.bits == WIFI_ACT_POST_SCAN_DONE);
  CHECK(s.scan == WIFI_SCAN_IDLE);
}

static void test_join_connected_disconnect_and_stale_callbacks() {
  WifiControlState s;
  WifiActions a;
  wifi_sm_init(&s, false);

  // Start a cached scan, then issue join: cached scan must be cancelled and completed.
  bool goOnAir = false, merged = false;
  CHECK(wifi_sm_scan_begin(&s, true, false, false, true, nullptr, 0, 10000, &a, &goOnAir, &merged) == 0);
  const uint64_t oldCachedTok = a.cached_token;

  uint32_t assocGen = 0;
  CHECK(wifi_sm_join_begin(&s, true, true, true, &a, &assocGen) == 0);
  CHECK(s.link == WIFI_LINK_JOINING);
  CHECK(s.scan == WIFI_SCAN_IDLE);
  CHECK((a.bits & (WIFI_ACT_CANCEL_CACHED_TIMER | WIFI_ACT_POST_SCAN_DONE)) ==
        (WIFI_ACT_CANCEL_CACHED_TIMER | WIFI_ACT_POST_SCAN_DONE));
  CHECK(s.join_pending);
  CHECK(s.keyed);

  // Stale cached timer from before join is dropped.
  wifi_sm_on_cached_scan_timer(&s, oldCachedTok, &a);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.stale_scan_dropped == 1);

  // Bogus OK without raw_sta_up is rejected.
  wifi_sm_on_connect_done(&s, WIFI_ASSOC_OK, false, -50, 10500, &a);
  CHECK(a.bits == WIFI_ACT_NONE);
  CHECK(s.link == WIFI_LINK_JOINING);
  CHECK(s.stale_assoc_dropped == 1);

  // Real connect completion transitions to CONNECTED.
  wifi_sm_on_connect_done(&s, WIFI_ASSOC_OK, true, -49, 10600, &a);
  CHECK(s.link == WIFI_LINK_CONNECTED);
  CHECK(!s.join_pending);
  CHECK(s.assoc_result == WIFI_ASSOC_OK);
  CHECK(s.link_up_ms == 10600);
  CHECK((a.bits & WIFI_ACT_POST_LINK_UP) != 0);
  CHECK((a.bits & WIFI_ACT_POST_ASSOC_DONE) != 0);
  CHECK((a.bits & WIFI_ACT_POST_LINK_METRICS) != 0);
  CHECK(a.assoc_modern && a.assoc_result == WIFI_ASSOC_OK && a.link_rssi_dbm == -49);

  // Scan within 15s settle window with fresh BSS is answered from cache (2000 ms).
  const uint32_t ch = 2462;
  CHECK(wifi_sm_scan_begin(&s, false, false, true, true, &ch, 1, 15000, &a, &goOnAir, &merged) == 0);
  CHECK(!goOnAir);
  CHECK(s.scan == WIFI_SCAN_CACHED);
  CHECK(a.cached_delay_ms == 2000);
  wifi_sm_abort_scan(&s, &a);
  CHECK(s.scan == WIFI_SCAN_IDLE);
  CHECK((a.bits & (WIFI_ACT_CANCEL_CACHED_TIMER | WIFI_ACT_POST_SCAN_DONE)) ==
        (WIFI_ACT_CANCEL_CACHED_TIMER | WIFI_ACT_POST_SCAN_DONE));

  // Scan after 15s settle window goes on air.
  CHECK(wifi_sm_scan_begin(&s, false, false, true, true, &ch, 1, 30000, &a, &goOnAir, &merged) == 0);
  CHECK(goOnAir);
  wifi_sm_scan_on_air_result(&s, 0, merged, &ch, 1, 30000);
  wifi_sm_on_hw_scan_done(&s, &a);
  CHECK(a.bits == WIFI_ACT_POST_SCAN_DONE);

  // RSSI link update while connected works; invalid positive RSSI ignored.
  wifi_sm_on_link_update(&s, true, -52, &a);
  CHECK(a.bits == WIFI_ACT_POST_LINK_METRICS && a.link_rssi_dbm == -52);
  wifi_sm_on_link_update(&s, true, 0, &a);
  CHECK(a.bits == WIFI_ACT_NONE);

  // Explicit disconnect enters DISCONNECTING -> link hidden, scans return -2 (EBUSY),
  // late link_lost & connect_done are dropped, finish returns to IDLE.
  bool proceed = false;
  const uint32_t discGen = wifi_sm_disconnect_begin(&s, &a, &proceed);
  CHECK(proceed);
  CHECK(s.link == WIFI_LINK_DISCONNECTING);
  CHECK(!wifi_sm_link_visible(&s));
  CHECK((a.bits & WIFI_ACT_POST_LINK_DOWN) != 0 && !a.link_down_involuntary);
  CHECK(wifi_sm_scan_begin(&s, false, false, false, false, nullptr, 0, 31000, &a, &goOnAir, &merged) == -2);

  wifi_sm_on_link_lost(&s, 3, &a);
  CHECK(a.bits == WIFI_ACT_NONE && s.stale_link_dropped == 1);
  wifi_sm_on_connect_done(&s, WIFI_ASSOC_OK, true, -50, 31100, &a);
  CHECK(a.bits == WIFI_ACT_NONE && s.stale_assoc_dropped == 2);

  wifi_sm_disconnect_finish(&s, discGen);
  CHECK(s.link == WIFI_LINK_IDLE);
  CHECK(wifi_sm_link_visible(&s));
}

static void test_link_lost_during_join_and_keep_join() {
  WifiControlState s;
  WifiActions a;
  wifi_sm_init(&s, false);

  uint32_t assocGen = 0;
  CHECK(wifi_sm_join_begin(&s, false, false, true, &a, &assocGen) == 0);
  wifi_sm_on_link_lost(&s, 7, &a);
  CHECK(s.link == WIFI_LINK_IDLE);
  CHECK(!s.join_pending);
  CHECK((a.bits & WIFI_ACT_POST_LINK_DOWN) != 0 && a.link_down_involuntary && a.link_down_reason == 7);
  CHECK((a.bits & WIFI_ACT_POST_ASSOC_DONE) != 0 && a.assoc_result == WIFI_ASSOC_FAILED && !a.assoc_modern);

  // wifi-aj=2 keep_join ignores explicit disconnect.
  wifi_sm_init(&s, true);
  bool proceed = true;
  wifi_sm_disconnect_begin(&s, &a, &proceed);
  CHECK(!proceed);
  CHECK(a.bits == WIFI_ACT_NONE);
}

int main() {
  test_initial_and_cached_scan();
  test_on_air_scan_and_power_generation_isolation();
  test_join_connected_disconnect_and_stale_callbacks();
  test_link_lost_during_join_and_keep_join();
  std::printf("wifi_state_machine_host: PASS (%d checks)\n", gChecks);
  return 0;
}
