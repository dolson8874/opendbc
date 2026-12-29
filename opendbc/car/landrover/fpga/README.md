# Defender direct-JTAG firmware assets

The default `defender.bin` and schema-2 `manifest.json` contain version
2.0.0/build 6: 1,460,968 bytes, offset 0, exclusive erase end 0x170000.
SHA-256: `1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370`.
Source: `27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0` (FPGA owner's local-only source).
Identity: `2F 02 00 00 06 00 00 00`. This adds the bounded CAN1 HUD warning test
while retaining steering, ACC, source4/5/6 logging and existing wire formats.

The bundled choices are build6 default/restoration, the explicit build13 ADAS
hold trial and the explicit build14 single-byte trial. Old saved build3/4/5/7/9/10/11 selections
resolve read-only to build6; they never start a job. Retired job IDs are rejected.
Historical image bytes remain in Git history and are no longer shipped here.
Identity is a board report, not source/bitstream attestation.

The host uses SHA-256 integrity verification without release signatures, as
requested on 2026-12-10. No public key, private key or signature is needed.
Expected image hash/version/build/size/source/part/range metadata is pinned in
host code independently of this manifest. Hashes detect changed bytes; they are
not publisher authentication or proof of correspondence to source code.

Board model `flexrayGateway` is the user-provided product identifier. PCB revision
is unknown and explicitly null; it is not inferred from the USB name. Target:
xa7s50csga324-1Q, MT25QL128/16 MiB, SPIx4 boot, 64 KiB erase sector.
`programmer_profile` selects the host's package-specific JTAG configuration.
`protocol_version` versions this profile metadata, not CAN diagnostics or SPI.

The host runtime tool/helper live in the app's
`openpilot/selfdrive/car/landrover/fpga/jtag_linux_arm64/`; opendbc keeps the
portable firmware bytes and pure checker. Schema 1 slot images and MCS are not
accepted. No A/B rollback or resume is added. The backend uses x1 flash writes,
separately from SPIx4 boot, and validates its configured target/erase region.
All physical program/Verify/reboot/relay/vehicle validation remains outstanding.


## Build13 warning and ADAS hold trial

`build13-warning-adas-hold/` contains 2.0.0/build13, source
`f99ccab7acf53748765264efa22366eca084ecc4` (FPGA owner local-only).
BIN1,490,908 bytes/SHA-256
`f34ca0ca753477c064fb201e40e6cf7f9c7e9d2e97e17a40095b82470646c77f`.
SPIx4/address0/erase end0x170000 and an independent programmer profile apply.
Raw sources4/5/6 and diagnostics remain. C1 and automatic warning requests
retain their bounded2s policy and fresh LEVEL behavior. Logical30ms/20ms
pulse/quiet/cap3 windows are not proven physical beep counts.

The ADAS trial uses same-token40/09 with forward transport counters and200ms
source/destination leases; it ORs the candidate M63 in each qualified forward
ID0D/class1 frame. This is not a verified launch-permission signal. Prepare
explicitly in Vehicle -> Land Rover, then observe a new ADAS release/press.
Host and Panda check current ACC/gear/wheel/pedal/identity and withdrawal.
Movement, cancellation, stale inputs and warning priority end the trial.
No independent original-M63-zero guard or ECU acknowledgement is claimed.
Power-cycle stale neutral+active queue replay is not completely solved by the
8-bit token/counter. No automatic flashing or fallback is performed.

## Build14 single-byte trial

`build14-fr31-byte-trial/` contains 2.0.0/build14 from the FPGA owner's
local-only image source `b600cd80ef3d9f4ee6b0621f038de04c80eb1343`.
BIN1,505,132 bytes/SHA-256
`3a6c6eaf5d70d311bc7d3f632035c1de4ed756edda56e1225acca6f567338497`.
SPIx4/address0/erase end0x170000 use an independent host-pinned profile.
Build6 and build13 bytes remain unchanged. Selecting this file never starts
programming, and neither installation nor a vehicle trial runs automatically.

The new CAN1 byte command is a separate DLC8/CRC channel. Each masked request
has a two-second absolute limit, a 200ms heartbeat lease and an explicit neutral
rearm. The host's optional per-byte sweep holds each permitted value for two
seconds and returns to OEM pass-through for one second before a new value.
Existing C1/automatic warning and ADAS hold behavior, raw sources4/5/6 and
logging diagnostics remain. A projected counter and cached protected C2 body
are distinct from the current source frame. Identity reports do not prove the
image hash; requests and header selection do not prove ECU acceptance.
The original cold-boot stale-queue and physical timing limitations remain.
