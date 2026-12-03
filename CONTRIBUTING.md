# Contributing to Design2CNC

Thanks for helping improve open-source automated CNC CAM!

## High-Impact Areas to Contribute
1. **Real-World STEP Edge Cases:** Attach minimal non-confidential `.step` files where classification, workholding, reach, or feature recognition fails or produces suboptimal operations.
2. **Controller & Post-Processor Verification:** Test generated G-code across the 55 built-in controller profiles (Fanuc, Haas, Siemens, Mitsubishi, Okuma, Brother, Syntec, etc.) and report dialect quirks.
3. **CAM Strategies:** High-speed adaptive/trochoidal roughing, richer 3D finishing strategies, and multi-axis extensions.
4. **Standard ISO Tooling & Fixtures:** Expanded generic tool geometry presets and workholding rules.

## Local Development

```bash
# Check full workspace
cargo check --workspace

# Run core tests
cargo test -p design2cnc -p d2cnc-clearnc -p d2cnc-classifier -p d2cnc-milling-math -p d2cnc-toolcat --lib

# Smoke test CLI
cargo run -p design2cnc --bin design2cnc --features cli -- machines
cargo run -p design2cnc --bin design2cnc --features cli -- compile examples/step/hard_jaw_pocket_plate.step \
  --material-family aluminum --controller mitsubishi_m80 --out-clearnc /tmp/plate.cnc --out-nc /tmp/plate.nc

# Verify browser WebAssembly build
cargo build --profile release-wasm --target wasm32-unknown-unknown \
  -p design2cnc --no-default-features --features wasm
```

## License
By contributing, you agree that your contributions will be licensed under the [MIT License](LICENSE).
