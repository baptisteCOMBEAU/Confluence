#include <string>

#include <raylib.h>

#include "core/Types.h"
#include "core/Version.h"
#include "render/Window.h"

int main()
{
    Window window({ 1280, 720 }, std::string("Confluence Template ") + GetVersionString());

    while (!window.ShouldClose())
    {
        BeginDrawing();
        ClearBackground(DARKGRAY);
        EndDrawing();
    }
    return 0;
}
