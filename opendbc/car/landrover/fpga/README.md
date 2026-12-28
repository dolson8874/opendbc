# Defender direct-JTAG firmware assets

The default `defender.bin` and schema-2 `manifest.json` contain version
2.0.0/build 6: 1,460,968 bytes, offset 0, exclusive erase end 0x170000.
SHA-256: `1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370`.
Source: `27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0` (FPGA owner's local-only source).
Identity: `2F 02 00 00 06 00 00 00`. This adds the bounded CAN1 HUD warning test
while retaining steering, ACC, source4/5/6 logging and existing wire formats.

The runtime choices are build6 default/restoration and the separate build10
counter trial. Old saved build3/4/5/7/9 choices resolve to build6 without
rewriting settings or starting a job. Retired job IDs are rejected.
Historical build5/build7 files remain archived, byte-identical and unregistered;
they cannot be selected or execute trials through the current release registry.
The build9 bundle is removed from the current tree. Identity is a board report,
not cryptographic source/bitstream attestation.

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


## Build10 independent-counter trial

`build10-warning-counter-logging/` contains the explicit2.0.0/build10 trial,
source `ea053a8b2e47228e9f7d32352c81fc75b8c11ea6`, BIN1,457,180 bytes,
SHA-256 `0958fda6038ac23cca5e53f61a645557983dc26ba754bbcbe8dd19576775e6af`.
SPIx4 boot at offset0, independent erase-end0x170000 and build10 host profile
are pinned. Build6 remains both default and restoration, with M70-only support;
exact10 enables twelve individually requested modes. Retired7/9 grant no trial
permission, although their read-only logging capability remains recognized.

Build10 learns C2 independently from two qualified originals, predicts K+2
for cycle+8, and uses the prior body for the other protected fields. Every normal
completion is checked; errors/unexpected counter/expiry invalidate confidence
and require relearning. A sudden phase jump at normal spacing can mispredict
once BEFORE completion reveals it. The next-frame fallback cannot undo that
frame. New-counter/old-body ECU acceptance and physical vehicle effects are
unverified. There is no whole-DADC4us delay; raw4/5/6 and diagnostics remain.

Regenerated internal CRC8 can hide current replaced-region errors or later
storage faults; outer CRC24 syndrome preservation is separate. Source5 current
input and source6 predicted-counter/prior-body output need not match bytes.
No new confidence/application ACK, unique frame ID or cache-age stamp is added.
Only the delivered BIN and curated manifest are bundled; FPGA source, BIT/MCS,
ZIP and generated build reports are excluded.

## Build11 warning runtime trial

`build11-warning-runtime-prototype/` is a separate2.0.0/build11 choice, source
`5be935e20b44dae461fe3f5a54fcd4e307172d7f` (FPGA owner local-only).
BIN1,490,908 bytes/SHA256
`c6aa064a5620a2824a19e025099f228110d3d92e11fb33699d07a04d27e6e297`;
SPIx4/address0/erase-end0x170000. Explicit trial display/event/manual2s,
pulse30ms/quiet20ms/cap3 describe OR windows, not physical tone validation.
LEVEL follows fresh SHOW. ADAS is OFF and legacy12 starts are unsupported by
this successor. Raw4/5/6 and diagnostics are preserved. Build6 is still both
default and restoration; build10 remains independently selectable. Current
image/container hashes were checked on PC; actual Flash/ECU/audio is unverified.
