#include "serialframes.h"
#include "defines.h"

namespace espmeshmesh {

static constexpr uint16_t MULTIPATH_SEND_HDR_SIZE = 7;  // target 4 + port 2 + pathLen 1

bool parseMultipathSend(const uint8_t *data, uint16_t len, MeshAddress &target, const uint8_t *&payload, uint16_t &payloadSize) {
  if (data == nullptr || len <= MULTIPATH_SEND_HDR_SIZE)
    return false;
  uint32_t address = uint32FromBuffer(data);
  uint16_t port = uint16FromBuffer(data + 4);
  uint8_t pathLen = data[6];
  uint16_t hdrSize = MULTIPATH_SEND_HDR_SIZE + pathLen * sizeof(uint32_t);
  if (len <= hdrSize)
    return false;
  target = MeshAddress(port, address, data + MULTIPATH_SEND_HDR_SIZE, pathLen, false);
  payload = data + hdrSize;
  payloadSize = len - hdrSize;
  return true;
}

static constexpr uint8_t CMD_MULTIPATH_RECV_ID = 0x77;
static constexpr uint16_t MULTIPATH_RECV_HDR_SIZE = 8;  // cmd 1 + source 4 + port 2 + pathLen 1

uint32_t multipathRecvFrameSize(const MeshAddress &from, uint16_t size) {
  return MULTIPATH_RECV_HDR_SIZE + (uint32_t) from.repeaters.size() * sizeof(uint32_t) + size;
}

uint16_t encodeMultipathRecv(uint8_t *out, uint16_t outSize, const MeshAddress &from, const uint8_t *payload, uint16_t size) {
  if (out == nullptr || (size > 0 && payload == nullptr) || from.repeaters.size() > 0xFF)
    return 0;
  uint32_t total = multipathRecvFrameSize(from, size);
  if (total > outSize)
    return 0;
  out[0] = CMD_MULTIPATH_RECV_ID;
  uint32toBuffer(out + 1, from.address);
  uint16toBuffer(out + 5, from.port);
  out[7] = (uint8_t) from.repeaters.size();
  uint8_t *p = out + MULTIPATH_RECV_HDR_SIZE;
  for (uint32_t r : from.repeaters) {
    uint32toBuffer(p, r);
    p += sizeof(uint32_t);
  }
  for (uint16_t i = 0; i < size; i++)
    p[i] = payload[i];
  return (uint16_t) total;
}

}  // namespace espmeshmesh
