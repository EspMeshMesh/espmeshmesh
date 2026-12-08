#include "recvdups.h"
#include "defines.h"
#include <cstdio>

using namespace espmeshmesh;
namespace espmeshmesh { extern uint32_t g_fake_millis; extern uint32_t g_fake_random; }

static int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static const uint32_t A = 0x00B56EC4;
static const uint32_t B = 0x00C0E5A8;

static void test_first_packet_is_new() {
  RecvDups d;
  CHECK(!d.checkDuplicateTable(A, 0, 1));
}

static void test_out_of_order_within_32_is_not_duplicate() {
  RecvDups d;
  d.checkDuplicateTable(A, 0, 1);
  d.checkDuplicateTable(A, 0, 3);
  CHECK(!d.checkDuplicateTable(A, 0, 2));
  // 31 behind the max is still tracked
  d.checkDuplicateTable(A, 0, 40);
  CHECK(!d.checkDuplicateTable(A, 0, 9));
}

static void test_exact_repeat_is_duplicate() {
  RecvDups d;
  d.checkDuplicateTable(A, 0, 5);
  CHECK(d.checkDuplicateTable(A, 0, 5));
}

static void test_late_repeat_is_duplicate() {
  RecvDups d;
  d.checkDuplicateTable(A, 0, 1);
  d.checkDuplicateTable(A, 0, 3);
  d.checkDuplicateTable(A, 0, 2);
  CHECK(d.checkDuplicateTable(A, 0, 2));
  CHECK(d.checkDuplicateTable(A, 0, 1));
  CHECK(d.checkDuplicateTable(A, 0, 3));
}

static void test_far_behind_restarts_sequence() {
  // A seqno more than 32 behind the window is a new sequence (the sender rebooted
  // or its counter was re-randomised), as the 1.7 filter did for anything >= 5 behind.
  RecvDups d;
  d.checkDuplicateTable(A, 0, 100);
  CHECK(!d.checkDuplicateTable(A, 0, 60));
  CHECK(d.checkDuplicateTable(A, 0, 60));
  CHECK(!d.checkDuplicateTable(A, 0, 61));
}

static void test_wraparound_65535_to_0_is_new() {
  RecvDups d;
  d.checkDuplicateTable(A, 0, 65534);
  d.checkDuplicateTable(A, 0, 65535);
  CHECK(!d.checkDuplicateTable(A, 0, 0));
  CHECK(!d.checkDuplicateTable(A, 0, 1));
  CHECK(d.checkDuplicateTable(A, 0, 65535));
}

static void test_big_jump_resets_window() {
  RecvDups d;
  d.checkDuplicateTable(A, 0, 1);
  CHECK(!d.checkDuplicateTable(A, 0, 1000));
  CHECK(d.checkDuplicateTable(A, 0, 1000));
}

static void test_sources_and_handles_are_independent() {
  RecvDups d;
  d.checkDuplicateTable(A, 0, 7);
  CHECK(!d.checkDuplicateTable(B, 0, 7));
  CHECK(!d.checkDuplicateTable(A, 1, 7));
  CHECK(d.checkDuplicateTable(A, 0, 7));
}

static void test_entries_expire_after_30s() {
  g_fake_millis = 1000;
  RecvDups d;
  d.checkDuplicateTable(A, 0, 7);
  g_fake_millis += 31000;
  d.loop();
  g_fake_millis += 31000;
  d.loop();
  CHECK(!d.checkDuplicateTable(A, 0, 7));
  g_fake_millis = 0;
}

static void test_random_initial_seqno_uses_rng() {
  g_fake_random = 0xABCD1234;
  CHECK(randomSequenceNumber() == 0x1234);
  g_fake_random = 0x00005678;
  CHECK(randomSequenceNumber() == 0x5678);
}

int main() {
  test_first_packet_is_new();
  test_out_of_order_within_32_is_not_duplicate();
  test_exact_repeat_is_duplicate();
  test_late_repeat_is_duplicate();
  test_far_behind_restarts_sequence();
  test_wraparound_65535_to_0_is_new();
  test_big_jump_resets_window();
  test_sources_and_handles_are_independent();
  test_entries_expire_after_30s();
  test_random_initial_seqno_uses_rng();
  if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
  std::printf("all recvdups tests passed\n");
  return 0;
}
