#include <string>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "core/Version.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

// Test scene for the Draw debug API: pick a shape in the ImGui panel and tweak it live.

enum class TestShape { Circle, Square, Rec, Line2D, Text, Sphere, Cube, Line3D, Count };

constexpr char const* c_shapeNames[] = { "Circle (2D)", "Square (2D)", "Rec (2D)", "Line (2D)", "Text (2D)",
                                         "Sphere (3D)", "Cube (3D)", "Line (3D)" };
static_assert(sizeof(c_shapeNames) / sizeof(c_shapeNames[0]) == static_cast<int>(TestShape::Count));

struct TestState
{
    int  shape     = static_cast<int>(TestShape::Cube);
    bool wireframe = false;
    bool grid      = true;
    float thickness = 2.0f;             // 2D outlines and lines (pixels)

    // 2D: screen pixels
    vec2 pos2  = { 640.0f, 360.0f };
    vec2 size2 = { 120.0f, 80.0f };     // x = radius / side, xy = rectangle size
    vec2 end2  = { 900.0f, 500.0f };    // line end
    char text[128] = "Hello Confluence";

    // 3D: world units
    vec3 pos3  = { 0.0f, 1.0f, 0.0f };
    vec3 size3 = { 2.0f, 2.0f, 2.0f };  // x = radius, xyz = cube size
    vec3 end3  = { 3.0f, 3.0f, -2.0f }; // line end

    float color[4] = { 1.0f, 0.4f, 0.2f, 1.0f };
};

static bool Is3D(TestShape _shape)
{
    return _shape >= TestShape::Sphere;
}

static Color ToColor(float const _c[4])
{
    return Color{ static_cast<unsigned char>(_c[0] * 255.0f), static_cast<unsigned char>(_c[1] * 255.0f),
                  static_cast<unsigned char>(_c[2] * 255.0f), static_cast<unsigned char>(_c[3] * 255.0f) };
}

static void DrawPanel(TestState& _s)
{
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(320.0f, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::Begin("Draw Test");

    ImGui::Combo("Shape", &_s.shape, c_shapeNames, static_cast<int>(TestShape::Count));
    TestShape const shape = static_cast<TestShape>(_s.shape);

    ImGui::SeparatorText(Is3D(shape) ? "World (units)" : "Screen (pixels)");

    switch (shape)
    {
    case TestShape::Circle:
        ImGui::DragFloat2("Center", &_s.pos2.x, 1.0f);
        ImGui::DragFloat("Radius", &_s.size2.x, 0.5f, 1.0f, 1000.0f);
        break;
    case TestShape::Square:
        ImGui::DragFloat2("Center", &_s.pos2.x, 1.0f);
        ImGui::DragFloat("Side", &_s.size2.x, 0.5f, 1.0f, 1000.0f);
        break;
    case TestShape::Rec:
        ImGui::DragFloat2("Center", &_s.pos2.x, 1.0f);
        ImGui::DragFloat2("Size", &_s.size2.x, 0.5f, 1.0f, 2000.0f);
        break;
    case TestShape::Line2D:
        ImGui::DragFloat2("Start", &_s.pos2.x, 1.0f);
        ImGui::DragFloat2("End", &_s.end2.x, 1.0f);
        break;
    case TestShape::Text:
        ImGui::DragFloat2("Position", &_s.pos2.x, 1.0f);
        ImGui::InputText("Text", _s.text, sizeof(_s.text));
        break;
    case TestShape::Sphere:
        ImGui::DragFloat3("Center", &_s.pos3.x, 0.05f);
        ImGui::DragFloat("Radius", &_s.size3.x, 0.01f, 0.01f, 50.0f);
        break;
    case TestShape::Cube:
        ImGui::DragFloat3("Center", &_s.pos3.x, 0.05f);
        ImGui::DragFloat3("Size", &_s.size3.x, 0.01f, 0.01f, 50.0f);
        break;
    case TestShape::Line3D:
        ImGui::DragFloat3("Start", &_s.pos3.x, 0.05f);
        ImGui::DragFloat3("End", &_s.end3.x, 0.05f);
        break;
    default: break;
    }

    ImGui::SeparatorText("Style");
    ImGui::ColorEdit4("Color", _s.color);

    bool const hasWireframe = shape != TestShape::Line2D && shape != TestShape::Line3D && shape != TestShape::Text;
    ImGui::BeginDisabled(!hasWireframe);
    ImGui::Checkbox("Wireframe", &_s.wireframe);
    ImGui::EndDisabled();
    bool const hasThickness = !Is3D(shape) && shape != TestShape::Text && (_s.wireframe || shape == TestShape::Line2D);
    ImGui::BeginDisabled(!hasThickness);
    ImGui::DragFloat("Thickness", &_s.thickness, 0.1f, 0.5f, 100.0f, "%.1f px");
    ImGui::EndDisabled();
    ImGui::Checkbox("Grid", &_s.grid);

    ImGui::Separator();
    ImGui::Text("%d FPS", GetFPS());

    ImGui::End();
}

static void SubmitShape(TestState const& _s)
{
    Color const color = ToColor(_s.color);
    bool const  wf    = _s.wireframe;

    switch (static_cast<TestShape>(_s.shape))
    {
    case TestShape::Circle: wf ? Draw::CircleWF(_s.pos2, _s.size2.x, color, _s.thickness) : Draw::Circle(_s.pos2, _s.size2.x, color); break;
    case TestShape::Square: wf ? Draw::SquareWF(_s.pos2, _s.size2.x, color, _s.thickness) : Draw::Square(_s.pos2, _s.size2.x, color); break;
    case TestShape::Rec:    wf ? Draw::RecWF(_s.pos2, _s.size2, color, _s.thickness) : Draw::Rec(_s.pos2, _s.size2, color);      break;
    case TestShape::Line2D: Draw::Line(_s.pos2, _s.end2, color, _s.thickness); break;
    case TestShape::Text:   Draw::Text(_s.pos2, _s.text, color); break;
    case TestShape::Sphere: wf ? Draw::SphereWF(_s.pos3, _s.size3.x, color) : Draw::Sphere(_s.pos3, _s.size3.x, color); break;
    case TestShape::Cube:   wf ? Draw::CubeWF(_s.pos3, _s.size3, color)     : Draw::Cube(_s.pos3, _s.size3, color);     break;
    case TestShape::Line3D: Draw::Line(_s.pos3, _s.end3, color); break;
    default: break;
    }
}

int main()
{
    Window window({ 1280, 720 }, std::string("Confluence Draw Test ") + GetVersionString());
    ImGuiLayer::Init();

    Camera3D camera   = {};
    camera.position   = { 8.0f, 6.0f, 8.0f };
    camera.target     = { 0.0f, 0.0f, 0.0f };
    camera.up         = { 0.0f, 1.0f, 0.0f };
    camera.fovy       = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    TestState state;

    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        DrawPanel(state);

        // Orbit the camera with the right mouse button, unless ImGui is using the mouse
        if (!ImGui::GetIO().WantCaptureMouse && IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
            UpdateCamera(&camera, CAMERA_THIRD_PERSON);

        SubmitShape(state);

        BeginDrawing();
        ClearBackground(DARKGRAY);

        BeginMode3D(camera);
        if (state.grid)
            DrawGrid(20, 1.0f);
        Draw::Flush3D();
        EndMode3D();

        Draw::Flush2D();
        ImGuiLayer::EndFrame();

        EndDrawing();
    }

    ImGuiLayer::Shutdown();
    return 0;
}
