# Contributing

- Open an issue before larger changes.
- Use Conventional Commit messages (`feat:`, `fix:`, `docs:`, `refactor:`, `test:`, `chore:`).
- The component must not depend on the application: no includes from the host project, integration only through `include/`.
- Run the host tests before sending a change: `sh host_test/run.sh`. Add a test for new logic that does not need hardware (fake `zb_radio_io_t` as in `host_test/test_radio.c`).
- Build the example: `cd examples/radio_only && idf.py set-target esp32 && idf.py build`.
- The component never includes a header of xzg_zigbee_coordinator or the application; it only talks to the chip through `zb_radio_io_t`.
- Flashing code: bounded buffers, every length checked, no whole file in RAM.
- Contributions are licensed under the component license (GPL-3.0).
