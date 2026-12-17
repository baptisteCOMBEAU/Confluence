#include "render/Window.h"

#include <raylib.h>

Window::Window(glm::ivec2 _size, std::string const& _title)
{
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(_size.x, _size.y, _title.c_str());
    SetTargetFPS(60);
}

Window::~Window()
{
    CloseWindow();
}

bool Window::ShouldClose() const
{
    return WindowShouldClose();
}
