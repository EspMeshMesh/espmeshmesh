#pragma once
#include "meshaddress.h"
#include <cstdint>

namespace espmeshmesh {

/**
 * @brief Parse a serial CMD_MULTIPATH_SEND frame sent by meshmeshgo.
 * Layout (after the command byte 0x76): target u32 LE, port u16 LE, pathLen u8,
 * pathLen * u32 LE, payload.
 * @param data pointer to the byte after 0x76
 * @param len number of bytes available from data
 * @param target filled with port, target address and path (forward order)
 * @param payload pointer to the payload inside data
 * @param payloadSize payload length (> 0 on success)
 * @return true if the frame is well formed
 */
bool parseMultipathSend(const uint8_t *data, uint16_t len, MeshAddress &target, const uint8_t *&payload, uint16_t &payloadSize);

}  // namespace espmeshmesh
