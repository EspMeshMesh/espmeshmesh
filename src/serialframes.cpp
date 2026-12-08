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

}  // namespace espmeshmesh
