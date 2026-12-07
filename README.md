# Confluence

A C++20 project using the CMake build system.

## Architecture & Roadmap

![Architecture and roadmap](docs/architecture-roadmap.png)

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

- `src/core` - `Confluence::Core`, links glm
- `src/render` - `Confluence::Render`, links raylib and glm
- `apps/` - executables, each linking Core and Render
- `vendor/` - third-party sources: raylib 6.2, glm, Dear ImGui 1.93.1
- `cmake/` - warning flags and dependency setup
