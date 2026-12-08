#include "serialframes.h"
#include <cstdio>
#include <cstdlib>

using namespace espmeshmesh;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void test_path_is_read_after_header() {
  // 76 | 00332211 | A700 | 02 | 44332211 55332211 | DE AD
  const uint8_t f[] = {0x11,0x22,0x33,0x00, 0xA7,0x00, 0x02,
                       0x11,0x33,0x44,0x00, 0x11,0x33,0x55,0x00, 0xDE,0xAD};
  MeshAddress t; const uint8_t *p = nullptr; uint16_t n = 0;
  CHECK(parseMultipathSend(f, sizeof f, t, p, n));
  CHECK(t.address == 0x00332211);
  CHECK(t.port == 0xA7);
  CHECK(t.repeaters.size() == 2);
  CHECK(t.repeaters.size() == 2 && t.repeaters[0] == 0x00443311 && t.repeaters[1] == 0x00553311);
  CHECK(n == 2 && p != nullptr && p[0] == 0xDE && p[1] == 0xAD);
}

static void test_no_path_2hop_neighbour() {
  // target 0x0060B56EC4? use 0x006E60B5 ; port 0
  const uint8_t f[] = {0xC4,0x6E,0xB5,0x00, 0x00,0x00, 0x00, 0x01,0x02,0x03};
  MeshAddress t; const uint8_t *p = nullptr; uint16_t n = 0;
  CHECK(parseMultipathSend(f, sizeof f, t, p, n));
  CHECK(t.address == 0x00B56EC4);
  CHECK(t.port == 0);
  CHECK(t.repeaters.empty());
  CHECK(n == 3 && p[0] == 0x01);
}

static void test_rejects_truncated_path() {
  // pathLen = 3 but only 2 path entries and no payload
  const uint8_t f[] = {0x11,0x22,0x33,0x00, 0x00,0x00, 0x03, 0x11,0x33,0x44,0x00, 0x11,0x33,0x55,0x00};
  MeshAddress t; const uint8_t *p = nullptr; uint16_t n = 0;
  CHECK(!parseMultipathSend(f, sizeof f, t, p, n));
}

static void test_rejects_header_only() {
  const uint8_t f[] = {0x11,0x22,0x33,0x00, 0x00,0x00, 0x00};
  MeshAddress t; const uint8_t *p = nullptr; uint16_t n = 0;
  CHECK(!parseMultipathSend(f, sizeof f, t, p, n));
  CHECK(!parseMultipathSend(nullptr, 0, t, p, n));
}

int main() {
  test_path_is_read_after_header();
  test_no_path_2hop_neighbour();
  test_rejects_truncated_path();
  test_rejects_header_only();
  if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
  std::printf("all serialframes tests passed\n");
  return 0;
}
