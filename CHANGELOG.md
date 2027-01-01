# emon32 Change Log

> [!NOTE]
> Only changes between tags will be described here. Changes are sorted by descending time.

## v1.3.0

- RFM Rx mode allows Tx6 to act as OEM base.
  - Support emonTH2, emonTH3, and emonTx6 nodes.
- Support for external precision time base (v1.1 hardware only).
- Hardware presence indication for CT expander (v1.1 hardware only).
- Power switch for Raspberry Pi (v1.1 hardware only).
- Correct mapping of saved DS18B20 to logical position.
- Disabled CT no longer clears Wh accumulated.
- Saved Wh used only on first CM setup.
- Reject integers greater than 32b size.
- Correctly disable inactive pulse inputs.
- Correct activation of OPA inputs.
- Saved voltage phase is loaded.
- Changing mains frequency updates report time.
- Accumulators saved based on each channel.
- Manual report trigger uses correct time period.
- More robust handling of NVM errors.
- Confirmation requires a complete `y` line; a following command starting with `y` (e.g. `ye1 100`) no longer confirms.

## v1.2.1

- Add manifest in CI for build information. No functional change.

## v1.2.0

- Added frequency monitoring.
- Added phase and ampltitude calibration commands.
- Improved unsaved change indication.
- Allow viewing saved configurations.
- Energy/pulse values can be set.
- Datalog is now updated when no external V sense.

## v1.1.1

- Fix DMA offset error introduced in v1.1.0.
- Report new value when setting assumed voltage.
- Centre release hash correctly on OLED.

## v1.1.0

> [!WARNING]
> This release is non-functional, do not use.

- Support for general purpose analog input.
- Indication of when safe to remove power.

## v1.0

- Initial public release.
