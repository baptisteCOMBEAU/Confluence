#pragma once

#include <string>

#include <glm/glm.hpp>

// Thin RAII wrapper around raylib's single window.
class Window
{
public:
    Window(glm::ivec2 _size, std::string const& _title);
    ~Window();

    Window(Window const&) = delete;
    Window& operator=(Window const&) = delete;

    bool ShouldClose() const;
};
