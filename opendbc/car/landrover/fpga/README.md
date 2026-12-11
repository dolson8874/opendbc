# Defender direct-JTAG firmware assets

The supplied Defender firmware is included as `defender.bin` with a schema-2
`manifest.json`: version 2.0.0/build 2, 1,541,500 bytes, offset 0 and erase end
0x180000. The expected full-image SHA-256 is
`ddbd005e4d6b08360d9a99b6dc00e8ea9dfd916d3d563b8592351a46a7f1aa7f`.
Build 2 preserves the build 1 H/display-unit pairing in CAN1 0x1FB format 1.
It includes the delivered internal timing/DRC cleanup and reports identity
`2F 02 00 00 02 00 00 00`; external board I/O remains unvalidated.
The compatible host and actual Panda firmware must be installed first. The
earlier build 0 and build 1 images are preserved in the shared firmware delivery for recovery.
Local integration checks and actual C3 programming/hardware validation are
recorded separately; the image is not evidence of a tested vehicle setup.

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
