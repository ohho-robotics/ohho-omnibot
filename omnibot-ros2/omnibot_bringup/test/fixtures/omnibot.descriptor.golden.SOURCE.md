# Fixture source

`omnibot.descriptor.golden.json` is a byte-identical vendored copy of the
ohho-os-emitted OmniBot descriptor (telemetry.kind `real`):

- Origin repo: `ohho-os/ohho-sdk` (read-only reference; CI must not check it out)
- Origin path: `packages/schemas/ohho.descriptor.v1/vectors/descriptor/valid/omnibot.json`
- Origin commit: `befddd8161b18d21a7dde71d592f91a4daca85ba`

That file is `robot_descriptor("omnibot")` from ohho-os. The same bytes are
vendored in ohho-os at `ohho/contracts/vendor/ohho.descriptor.v1/vectors/omnibot.json`.
The drift test in `../test_descriptor.py` compares the assembled
`robot_descriptor.yaml` to this document field by field. The only runtime-only
field is `telemetry.kind` (a sim launch sets `sim`; this file is `real`).

Update the fixture only by copying a new ohho-sdk export of that path, byte for
byte, with LF line endings. Do not edit it by hand.
