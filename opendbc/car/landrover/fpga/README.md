# Defender direct-JTAG firmware assets

The default `defender.bin` and schema-2 `manifest.json` contain version
2.0.0/build 6: 1,460,968 bytes, offset 0, exclusive erase end 0x170000.
SHA-256: `1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370`.
Source: `27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0` (FPGA owner's local-only source).
Identity: `2F 02 00 00 06 00 00 00`. This adds the bounded CAN1 HUD warning test
while retaining steering, ACC, source4/5/6 logging and existing wire formats.

The `build5/` directory preserves the previous image/manifest byte for byte:
1,456,984 bytes, SHA-256 `93b2b6c2445df69e11a719d0d8100893a82e2a108ad1a9fe3185f621300b645d`,
source `faf833239bc8382bdade462ec0ba7224f360a521`. Build5 does not support the warning test.
The runtime choices are build6 update / build5 restore; build3 is retired.
Both exact host profiles use erase end 0x170000, with independently pinned metadata.
Explicit restoration is a full single-image rewrite, never automatic rollback.
Old build4/build5 update selections resolve to build6; old build3 restoration
resolves to build5. New build5 restoration uses a distinct saved choice.
Identity is a board report, not cryptographic source/bitstream attestation.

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


## Explicit warning trial choices

`build7-warning-test-nolog/` retains the previously published no-log trial.
Its whole-DADC 4 us delay has not been qualified for vehicle inline use.
`build9-warning-cache-logging/` is the explicit 2.0.0/build9 logging trial,
source `4dc8f1d2bb9f0415c3754309078968956b0c4aef`, BIN 1,502,020 bytes,
SHA-256 `2b70db849f9be859cb2d1590690817dfa330308ec6f235f4a8cb45a799ff7a8c`.
It uses SPIx4 boot at offset0, independent erase end0x170000 and its own host
profile. Both trials expose twelve manually selected warning operations;
normal build6/default and build5/restore behavior remain as above.

Build9 restores source4/5/6 and diagnostics, removes the whole-direction
4 us delay and replays the complete prior qualified C2 protected region,
including counter/state/unknown bits. Counter repetition/skips and ECU
acceptance remain unverified. Regenerated internal CRC8 may hide errors in
the replaced current region or cache storage; outer CRC24 syndrome checking
is separate. Source5 current input and source6 reconstructed output need not
match byte for byte. These are FPGA-owner digital results, not board or
vehicle validation. No source tree, BIT/MCS/ZIP or generated build report is
bundled here; the exact delivered BIN and curated manifest are retained.
