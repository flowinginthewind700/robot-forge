# Third-party notices

This repository bundles third-party runtimes, fonts and data assets. They are
**not** covered by the repository's MIT license; each keeps its own license
and copyright.

The MIT license ([LICENSE](LICENSE)) covers the application source code:
the hand-written code in `src/` (everything except `src/vendor/`) and `scripts/`.

| Asset | Location | License / rights |
| --- | --- | --- |
| MuJoCo 4.1.0 (WebAssembly build) | `public/data/mujoco.js`, `mujoco.wasm` | Apache-2.0, (c) DeepMind Technologies |
| ONNX Runtime Web 1.31.1 | `public/data/ort.wasm.min.js`, `ort-wasm-glue.js`, `ort-wasm.wasm` | MIT, (c) Microsoft Corporation |
| three.js r128 | `src/vendor/three.module.min.js` | MIT, (c) three.js authors |
| IBM Plex Sans / Mono | `public/fonts/` | SIL OFL 1.1, (c) IBM Corp; full text in `public/fonts/IBMPlexMono-OFL.txt` |
| Robot models, motion recordings, live reference trajectories, policy weights | `public/data/base_*.json`, `roll_*.json`, `live_*.json`, `config.json`, `live_index.json`, `policy_onnx_part*.json` | From the *Build Your Own Robot* studio (<https://canonmimic.github.io/build-your-own-robot/>, canonmimic). Rights remain with the original authors; bundled unmodified for local research and education with attribution. |

If you are a rights holder and would like an asset removed or attributed
differently, please open an issue.
