# UDP OTA lab notes: espmeshmesh 1.8.0

Branch `feat/ota-udp-multipath`. Companion notes:
meshmeshgo `docs/udp-ota-lab-notes.md` (branch `feat/ota-udp-multipath`) and
esphome-meshmesh `docs/udp-ota-lab-notes.md` (branch `feat/ota-udp-multipath`).

## What this library adds

- New serial frame 0x77 `CMD_MULTIPATH_RECV` (`77 source u32 LE, port u16 LE, pathLen u8,
  path u32 LE x n (reply order), payload`). A coordinator with a uart binds mesh port 0xA7
  and forwards its multipath datagrams to the host.
- Recvdups: 32-bit bitmap window, so reordered packets are not dropped as duplicates.
- Random initial seqno for MultiPath, Unicast, StarPath and ConnectedPath.
- MeshSocket: configurable datagram receive buffer; `SocketDatagram` frees with `delete[]`.

## Lab matrix (MP20, 2026-12-08)

Setup: coordinator B575B8 on ttyUSB0 at 115200 baud; nodes node1 C0E5A8, node2 B56EC4,
ESP8266 7560D3 (node3 C16BC8 is not on USB). Starpath topology:
B575B8–C0E5A8, B575B8–B56EC4, C0E5A8–C16BC8, C0E5A8–7560D3.
Client: ESPHome 2026.11.2 `esphome upload`. Images: about 495 KB compressed (ESP32 nodes),
264 KB compressed (ESP8266). During most runs node2 and node1 were reached through the
ESP8266 as repeater ("2 hops"). Times are the ESPHome "Upload took" / "Update took" values.

| # | Target, OtaUdpMode | Path | Result | Upload / total update |
|---|---|---|---|---|
| 1 | node2, off | connectpath TCP, 2 hops | TCP, OK | 58.83 s / 59.01 s |
| 2 | node1, force | direct | UDP, OK | 50.81 s / 51.66 s |
| 3 | node2, force (before serial short-write fix) | direct | UDP, OK; serial port closed for 12 s mid-run | 59.97 s / 60.99 s |
| 3b | node2, force (after fix) | multipath, 2 hops | UDP, OK; 1 datagram dropped by queue bound | 49.73 s / 50.84 s |
| 4 | node2, auto | 2 hops | stayed on TCP (clean handshake), OK | 58.90 s / 59.09 s |
| 5 | ESP8266, force | direct | UDP, OK | 34.60 s / 35.34 s |
| 6 | node2, OTA password, force | 2 hops | UDP + Noise, OK (repeat run after rejoin also OK) | 50.86 s; repeat 47.71 s |
| 7a | node2, ESP8266 repeater reset during handshake | 2 hops | ESPHome retried once, then UDP, OK | 50.72 s upload; 150 s wall |
| 7b | node2, repeater reset 15 s into upload | 2 hops | OK; repeater back < 1 s, 1 frame lost | 48.43 s |
| 7c | node2, repeater held in reset 8 s during upload | 2 hops | OK; data stalled 8 s, resumed | 55.87 s |
| 8a | node1 + ESP8266 concurrent (1 s apart) | shared repeater | node1 OK; ESP8266 **failed**: "ESP requests password, but no password given!" | — |
| 8b | same, ESP8266 started 8 s later | shared repeater | both OK | 65.5 s / 72.2 s |
| 8c | same, started together | shared repeater | both OK | 67.8 s / 78.9 s |

Row 6 note: the first password attempt fell back to TCP because of the meshmeshgo
`ShutdownServer` bug (see below), not because of the password; reruns went over UDP.

## Findings relevant to espmeshmesh

### Serial at 115200 baud is the bottleneck

On the same 2-hop route, UDP upload took about 48–51 s against about 59 s for connectpath TCP.
The UDP throughput (about 10 KB/s) is close to what the 115200 baud serial link can carry, so
the limit is now the host-to-coordinator serial line, not the radio. Two concurrent OTAs share
that bandwidth. The larger UDP benefit is expected on lossy multi-hop links, which this bench
does not reproduce.

### Decision: recvdups window reset

Stefano decided to keep the window-reset change: a seqno 32 or more behind the newest one
restarts the window and is accepted, instead of being dropped as a stale duplicate. This keeps
1.7's tolerance for a node that reboots and restarts its seqno.

### OPEN: row 8a concurrent OTA failure (to be investigated)

Setup: two OTAs at once (node1 and the ESP8266), both routed through the ESP8266 as repeater.
In 1 of 3 runs the ESP8266 upload failed with "ESP requests password, but no password given!".
What the coordinator serial log shows: two connectpath connections were being opened through
the same repeater. The coordinator passed the ESP8266's version reply to the host twice, and
ESPHome read the second copy as a password request.

The failure is in the TCP connectpath handshake, not in the UDP data phase. It may be older
connectpath behaviour, or it may be related to the 1.8.0 duplicate-filter change. Note that
ConnectedPath keys the dup filter on (source, handle), while seqnos are drawn per node and
shared across all of that node's connections. Not fixed yet; planned to be tested later.

### No rerouting around a dead repeater

While the ESP8266 repeater was held in reset (row 7c), the coordinator kept sending node2's
multipath datagrams through it (`transmission error for B56EC4 via 7560D3 ... after 4 try`),
even though node2 can reach the coordinator directly. The path comes from the starpath graph,
which only updates when nodes announce themselves. The OTA survived the 8 s outage; a longer
one depends on ESPHome's retry. A fallback path after repeated send errors is a possible later
improvement.

### Registry

ESPMeshMesh 1.8.0 is not published to the library registry yet. esphome-meshmesh's
`cg.add_library("ESPMeshMesh", "1.8.0")` will not resolve until it is.
