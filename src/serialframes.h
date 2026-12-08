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

/**
 * @brief Encode a CMD_MULTIPATH_RECV (0x77) frame for the host (coordinator -> meshmeshgo).
 * Layout: 0x77, source u32 LE, port u16 LE, pathLen u8, pathLen * u32 LE (reply order,
 * i.e. from.repeaters as built by MultiPath for the reverse path), payload.
 * @param out output buffer
 * @param outSize size of the output buffer
 * @param from source address of the multipath packet (port, address, repeaters)
 * @param payload multipath payload
 * @param size payload length
 * @return number of bytes written, or 0 if outSize is too small or the path is too long
 */
uint16_t encodeMultipathRecv(uint8_t *out, uint16_t outSize, const MeshAddress &from, const uint8_t *payload, uint16_t size);

/**
 * @brief Size of the CMD_MULTIPATH_RECV frame produced by encodeMultipathRecv.
 */
uint32_t multipathRecvFrameSize(const MeshAddress &from, uint16_t size);

}  // namespace espmeshmesh
