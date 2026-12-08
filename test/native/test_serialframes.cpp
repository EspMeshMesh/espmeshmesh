#include "serialframes.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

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

static void test_encode_multipath_recv_layout() {
  MeshAddress from(0xA7, 0x00B56EC4, std::vector<uint32_t>{0x00AABBCC});
  const uint8_t payload[] = {0x78, 0x79};
  uint8_t out[32] = {0};
  uint16_t n = encodeMultipathRecv(out, sizeof out, from, payload, sizeof payload);
  const uint8_t want[] = {0x77, 0xC4,0x6E,0xB5,0x00, 0xA7,0x00, 0x01, 0xCC,0xBB,0xAA,0x00, 0x78,0x79};
  CHECK(n == sizeof want);
  CHECK(std::memcmp(out, want, sizeof want) == 0);
  CHECK(multipathRecvFrameSize(from, 2) == sizeof want);
}

static void test_encode_multipath_recv_no_path() {
  MeshAddress from(0xA7, 0x00C0E5A8);
  const uint8_t payload[] = {0x40};
  uint8_t out[16] = {0};
  uint16_t n = encodeMultipathRecv(out, sizeof out, from, payload, 1);
  const uint8_t want[] = {0x77, 0xA8,0xE5,0xC0,0x00, 0xA7,0x00, 0x00, 0x40};
  CHECK(n == sizeof want);
  CHECK(std::memcmp(out, want, sizeof want) == 0);
}

static void test_encode_multipath_recv_too_small_returns_0() {
  MeshAddress from(0xA7, 0x00B56EC4, std::vector<uint32_t>{0x00AABBCC});
  const uint8_t payload[] = {0x78, 0x79};
  uint8_t out[13] = {0};  // needs 14
  CHECK(encodeMultipathRecv(out, sizeof out, from, payload, sizeof payload) == 0);
  CHECK(encodeMultipathRecv(nullptr, 64, from, payload, sizeof payload) == 0);
}

static void test_encode_then_parse_roundtrip_ota_size() {
  // A full ESPHome UDP OTA datagram (1232 B) over 2 repeaters fits a 0x600 serial frame.
  std::vector<uint8_t> payload(1232);
  for (size_t i = 0; i < payload.size(); i++) payload[i] = (uint8_t) i;
  MeshAddress from(0xA7, 0x00C16BC8, std::vector<uint32_t>{0x00B575B8, 0x00C0E5A8});
  std::vector<uint8_t> out(0x600);
  uint16_t n = encodeMultipathRecv(out.data(), out.size(), from, payload.data(), payload.size());
  CHECK(n == 8 + 8 + 1232);
  CHECK(std::memcmp(out.data() + 16, payload.data(), payload.size()) == 0);
}

int main() {
  test_encode_multipath_recv_layout();
  test_encode_multipath_recv_no_path();
  test_encode_multipath_recv_too_small_returns_0();
  test_encode_then_parse_roundtrip_ota_size();
  test_path_is_read_after_header();
  test_no_path_2hop_neighbour();
  test_rejects_truncated_path();
  test_rejects_header_only();
  if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
  std::printf("all serialframes tests passed\n");
  return 0;
}
