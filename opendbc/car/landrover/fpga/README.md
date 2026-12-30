# Defender direct-JTAG firmware assets

The default `defender.bin` and schema-2 `manifest.json` contain version
2.0.0/build 6: 1,460,968 bytes, offset 0, exclusive erase end 0x170000.
SHA-256: `1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370`.
Source: `27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0` (FPGA owner's local-only source).
Identity: `2F 02 00 00 06 00 00 00`. This adds the bounded CAN1 HUD warning test
while retaining steering, ACC, source4/5/6 logging and existing wire formats.

The bundled choices are build6 default/restoration and the explicit build15
warning trial. Old saved build3/4/5/7/9/10/11/13/14 selections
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


## Build15 warning / ADAS hold / single-byte trial

`build15-resident-warning/` contains 2.0.0/build15 from FPGA source
`dc027bd8b1aa234c64ee3efc258f5523e95d48b0` (local-only).
BIN1,539,752 bytes/SHA-256
`e76090ba3b27973436067b4eb32382c7d856a3b92608f1d5bda0e4d0e41e153a`.
SPIx4/address0/exclusive erase end **0x180000**,24 sectors of64KiB.
Do not reuse the build6/13/14 erase end0x170000 for this larger image.
Build6 files remain unchanged. Build13/14 packages are removed, while their
installed identities and wire meanings remain supported by the host runtime.
Selecting a firmware never starts programming automatically.

Build15 retains C1, ADAS hold, byte trials and source4/5/6 logging. A/B warning
patterns are supported with bounded tokens/leases. ADAS M63 is a trial hypothesis,
not a proven launch permission. Byte requests retain the two-second absolute
limit,200ms lease and neutral rearm. A predicted counter/cached C2 body is not
the current source body, and identity reports are not image attestation.

The image includes a resident JTAG-SPI bridge. Its Apache-2.0 license and upstream
provenance are shipped beside the manifest and BIN. The host's fresh-identity
resident-first-probe adapter remains pending; selecting build15 alone is not
permission to skip bridge loading or fall back to helper/JPROGRAM. Existing
helper support for the larger erase region has been checked offline.
Package hash checks and simulated update pipelines do not establish actual
board programming, boot, vehicle effects, physical sound or I/O timing.
