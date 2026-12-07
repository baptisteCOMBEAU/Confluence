#pragma once

// Minimal Dear ImGui backend for raylib (platform: raylib input, renderer: rlgl).
// Call order each frame:
//   ImGuiLayer::BeginFrame();  ...ImGui:: calls...  BeginDrawing(); ...; ImGuiLayer::EndFrame(); EndDrawing();
class ImGuiLayer
{
public:
    static void Init();         // after the window is created
    static void Shutdown();     // before the window is closed

    static void BeginFrame();   // feeds input, starts a new ImGui frame
    static void EndFrame();     // renders ImGui; call between BeginDrawing / EndDrawing, after everything else
};
