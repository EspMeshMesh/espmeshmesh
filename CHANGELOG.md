# Changelog

## v1.7.1

- Fix serial CMD_MULTIPATH_SEND: the repeater path was read from the payload instead of the header (data + 8), so multipath commands sent through the coordinator serial port were misrouted.

## v1.5.0

- Rewrite uart and wifi modules to separate platform specific code.
