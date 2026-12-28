# Repository Guidelines

## Agent-native interface

Public Agent usage is documented in [`docs/design/agent.md`](docs/design/agent.md). After building the CLIs, run `isat catalog` first. Do not treat GUI or Viewer screens as an Agent interface.

## Project Structure

The C++17 SfM toolkit and command-line tools live in `src/`, organized by domain (`algorithm/`, `database/`, `cli/`, and `util/`). C++ tests are alongside their modules and registered through CMake. The Electron desktop app and reconstruction viewer are separate projects in `sfm-gui/` and `sfm-viewer/`. Build and release scripts are in the repository root and `packaging/`. Living design docs are in `docs/design/`; the technical report is in `docs/report/`; development journals are in `docs/journal/`. Third-party dependencies are under `third_party/` and are managed as submodules.

## Build and Development

- `git clone --recurse-submodules ...` — fetch the required submodules.
- `./build.sh` — configure and build the native C++ command-line tools on Linux.
- `./build.sh gui` — build the native tools, Electron GUI, and viewer.
- `cmake --build build -j$(nproc)` — rebuild an existing CMake build tree.
- `ctest --test-dir build --output-on-failure` — run registered C++ tests.
- `npm --prefix sfm-gui run check` and `npm --prefix sfm-viewer run check` — syntax-check the JavaScript entry points.

## Style and Naming

Follow `.clang-format` for C++: LLVM-based style, two-space indentation, and a 100-column limit. Use descriptive `snake_case` filenames and functions; types generally use `PascalCase`. Keep code in the existing module directory and update its `CMakeLists.txt` when adding compiled sources or registered tests. Match the surrounding JavaScript style in the Electron projects.

## Testing

Use CMake/CTest for native tests; many test sources are named `test_*.cpp` or end in `_test.cpp`. Register runnable tests with `add_test` in the relevant CMake file. Run the focused test executable while iterating, then run CTest from `build/`. JavaScript changes should pass the relevant package's `npm run check` command.

## Commits and Pull Requests

Recent history favors concise imperative subjects, often with a scope, such as `fix(sfm): ...`, `test(sfm): ...`, or `docs: ...`. Keep changes focused. A pull request should explain the user-visible or technical change, note relevant build/test commands and results, link related issues when available, and include screenshots for GUI changes.

Agents must not sign git commits. Keep the human author and committer already configured for the repository. Do not add `Co-authored-by`, `Made-with`, `Generated-by`, or any other trailer or author field that names Cursor, cursoragent, Claude, Copilot, ChatGPT, or another agent. Do not change `user.name` or `user.email`. If a hook, template, or tool inserts an agent signature, strip it before push. The repository ships `.githooks/commit-msg` to reject those trailers.

## Fisheye Experiment Records

Record the complete analysis reports and conclusions of fisheye experiments in this repository under `docs/`, and add links to the relevant indexes, such as [`docs/README.md`](docs/README.md) and [`docs/journal/README.md`](docs/journal/README.md). Also record the timing and accuracy baselines used for comparisons in `docs/journal/`. Include the experimental configuration, results, conclusions, limitations, and referenced figures. A report stored only outside the repository, or a journal entry containing only part of the experimental data, does not satisfy this requirement. Complete these records and their index entries in the same change as the experiment results, including when the full report is also saved elsewhere.

## Releases

Follow [`docs/design/release.md`](docs/design/release.md). Align `VERSION`, GUI, Viewer, and CLI before tagging. Use `gh` to inspect pull requests, CI, and release assets, and keep fixing until the pre-release or release is complete.

## Configuration

Build out of tree and initialize submodules before compiling. CUDA features are detected/configured by CMake; describe any CUDA-specific assumptions when a change depends on them. Do not commit generated files from `build/` or local machine configuration.
