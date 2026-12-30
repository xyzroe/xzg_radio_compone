# Contributing

- Open an issue before larger changes.
- Use Conventional Commit messages (`feat:`, `fix:`, `docs:`, `refactor:`, `test:`, `chore:`).
- The component must not depend on the application: no includes from the host project, integration only through `include/`.
- Run the host tests before sending a change: `sh host_test/run.sh`. Add a test for new logic that does not need hardware (fake `zb_radio_io_t` as in `host_test/test_radio.c`).
- Build the example: `cd examples/radio_only && idf.py set-target esp32 && idf.py build`.
- The component never includes a header of xzg_zigbee_coordinator or the application; it only talks to the chip through `zb_radio_io_t`.
- Flashing code: bounded buffers, every length checked, no whole file in RAM.
- Contributions are licensed under the component license (GPL-3.0).

## Releases and consumers

No release-please here; a release is done by hand:

1. `chore: release X.Y.Z` PR: new CHANGELOG section + `version:` in `idf_component.yml`; merge after green `gh pr checks`.
2. Tag the merge commit: `git fetch origin && git tag vX.Y.Z origin/main && git push origin vX.Y.Z`
   (the release workflow creates the GitHub release); check `gh release view vX.Y.Z -R xyzroe/xzg_radio_component`.
3. Bump the consumers in the same work item, in this order (the ESP component manager takes only exact git refs, so every
   requirer must name the new tag itself):
   - [xzg_zigbee_coordinator](https://github.com/xyzroe/xzg_zigbee_coordinator): `fix(deps): require xzg_radio_component vX.Y.Z`
     in its `idf_component.yml`, host tests, merge, release it (its CONTRIBUTING.md has the checklist);
   - XZG: pin radio `vX.Y.Z` and the new coordinator tag in `main/idf_component.yml`, refresh `dependencies.lock`
     (XZG `docs/DEPENDENCIES.md`); `python3 tools/test/deps_consistency_test.py --online` must pass.
