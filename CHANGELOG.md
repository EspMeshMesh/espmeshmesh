# Changelog

## v1.8.0

- Serial protocol: new coordinator -> host frame `CMD_MULTIPATH_RECV` (0x77): `source u32 LE, port u16 LE, pathLen u8, path u32 LE * pathLen (reply order), payload`. The coordinator forwards every multipath packet received on mesh port `0xA7` (`MESHMESH_OTA_UDP_PORT`, ESPHome OTA UDP data phase) to the host. New `EspMeshMesh::bindSerialForwardPort()`.
- Uart: frames longer than the framed buffer are dropped instead of overrunning it.
- RecvDups: 32-entry bitmap window per source. Packets that arrive out of order are no longer dropped as duplicates; a seqno more than 32 behind restarts the window (sender rebooted).
- Random initial sequence numbers for multipath, unicast, starpath and connectpath, so a quickly rebooted node is not filtered by its neighbours.
- MeshSocket: `setRecvBufferSize()` / `recvBufferSize()` / `recvBufferUsed()` for the datagram queue (default 2048 B).
- Host unit tests in `test/native` (`make -C test/native test`): serial frames and RecvDups.

## v1.7.1

- Fix serial CMD_MULTIPATH_SEND: the repeater path was read from the payload instead of the header (data + 8), so multipath commands sent through the coordinator serial port were misrouted.

## v1.5.0

- Rewrite uart and wifi modules to separate platform specific code.
