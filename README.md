# Confluence

A C++20 project using the CMake build system.

## Architecture

![Architecture](docs/architecture.png)

Editable source: [`docs/Guide.excalidraw`](docs/Guide.excalidraw) (open it at [excalidraw.com](https://excalidraw.com) or with the VS Code Excalidraw extension).

## Requirements

- CMake 3.20 or higher
- Ninja
- C++ compiler with C++20 support

## Building

Configure and build with one of the CMake presets, `debug` or `release`:

```
cmake --preset debug
cmake --build out/build/debug
```

Executables are placed in `out/build/<preset>/bin`.

## Project Structure

- `src/core` - `Confluence::Core`, links glm and Threads: types, version, `SafeQueue<T>`, `ThreadPool` and `Barrier` (hand-made, reusable per phase)
- `src/render` - `Confluence::Render`, links raylib and glm
- `src/grid` - `Confluence::Grid`, links Core: Stable Fluids grid simulation (`FluidGrid` SoA with ghost cells, `Solver`, `BandDispatcher` splitting rows into bands over the `ThreadPool`)
- `apps/GridFluid` - interactive grid simulation: left drag adds density and force, right drag adds force only
- `apps/` - executables, each linking Core and Render
- `tests/` - CTest executables; run with `ctest --test-dir out/build/debug --output-on-failure`
- `vendor/` - third-party sources: raylib 6.2, glm, Dear ImGui 1.93.1
- `cmake/` - warning flags and dependency setup
