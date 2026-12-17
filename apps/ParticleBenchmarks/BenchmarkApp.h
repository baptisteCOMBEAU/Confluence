#pragma once

#include <string_view>

namespace Bench
{
    // Opens a window for one scene and runs its benchmark as soon as it starts: no arguments needed.
    // Results show in the panel and are saved to benchmark-<scene>-<date>.csv next to the executable.
    int RunApp(std::string_view _sceneName);
}
