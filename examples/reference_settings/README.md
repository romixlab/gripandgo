# rust-reference-settings

The reference solver's settings as a wire_weaver API: one `rw` property per setting, each with its type, default and doc. The reference solver (`examples/reference_rust`) serves it at the contract's `settings` slot; the simulator reads it to list, set and record the settings.

A crate of its own, so that a test or a host can read the API's bundle (`SOURCE_BUNDLE`) without the solver. `docs/contract.md`, "A solver's settings", describes the slot.
