#include "render/ImGuiLayer.h"

#include <cstdint>

#include <imgui.h>
#include <raylib.h>
#include <rlgl.h>

namespace
{
    struct KeyMap
    {
        KeyboardKey rl;
        ImGuiKey    im;
    };

    constexpr KeyMap c_keys[] = {
        { KEY_TAB, ImGuiKey_Tab },               { KEY_LEFT, ImGuiKey_LeftArrow },     { KEY_RIGHT, ImGuiKey_RightArrow },
        { KEY_UP, ImGuiKey_UpArrow },            { KEY_DOWN, ImGuiKey_DownArrow },     { KEY_PAGE_UP, ImGuiKey_PageUp },
        { KEY_PAGE_DOWN, ImGuiKey_PageDown },    { KEY_HOME, ImGuiKey_Home },          { KEY_END, ImGuiKey_End },
        { KEY_INSERT, ImGuiKey_Insert },         { KEY_DELETE, ImGuiKey_Delete },      { KEY_BACKSPACE, ImGuiKey_Backspace },
        { KEY_SPACE, ImGuiKey_Space },           { KEY_ENTER, ImGuiKey_Enter },        { KEY_ESCAPE, ImGuiKey_Escape },
        { KEY_KP_ENTER, ImGuiKey_KeypadEnter },
        { KEY_LEFT_CONTROL, ImGuiKey_LeftCtrl }, { KEY_RIGHT_CONTROL, ImGuiKey_RightCtrl },
        { KEY_LEFT_SHIFT, ImGuiKey_LeftShift },  { KEY_RIGHT_SHIFT, ImGuiKey_RightShift },
        { KEY_LEFT_ALT, ImGuiKey_LeftAlt },      { KEY_RIGHT_ALT, ImGuiKey_RightAlt },
        { KEY_LEFT_SUPER, ImGuiKey_LeftSuper },  { KEY_RIGHT_SUPER, ImGuiKey_RightSuper },
        { KEY_A, ImGuiKey_A }, { KEY_C, ImGuiKey_C }, { KEY_V, ImGuiKey_V },
        { KEY_X, ImGuiKey_X }, { KEY_Y, ImGuiKey_Y }, { KEY_Z, ImGuiKey_Z },
    };

    // --- Textures (ImGui 1.92+ texture API: the backend creates/updates/destroys on request) ---

    void HandleTexture(ImTextureData* _tex)
    {
        if (_tex->Status == ImTextureStatus_WantCreate)
        {
            // Font atlas is RGBA32 by default; we don't enable Alpha8.
            Image const image = { _tex->GetPixels(), _tex->Width, _tex->Height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
            Texture2D*  gpu   = new Texture2D(LoadTextureFromImage(image));
            SetTextureFilter(*gpu, TEXTURE_FILTER_BILINEAR);

            _tex->BackendUserData = gpu;
            _tex->SetTexID(static_cast<ImTextureID>(gpu->id));
            _tex->SetStatus(ImTextureStatus_OK);
        }
        else if (_tex->Status == ImTextureStatus_WantUpdates)
        {
            // Simplest correct approach: re-upload the whole buffer.
            UpdateTexture(*static_cast<Texture2D*>(_tex->BackendUserData), _tex->GetPixels());
            _tex->SetStatus(ImTextureStatus_OK);
        }
        else if (_tex->Status == ImTextureStatus_WantDestroy && _tex->UnusedFrames > 0)
        {
            if (Texture2D* gpu = static_cast<Texture2D*>(_tex->BackendUserData))
            {
                UnloadTexture(*gpu);
                delete gpu;
            }
            _tex->BackendUserData = nullptr;
            _tex->SetTexID(ImTextureID_Invalid);
            _tex->SetStatus(ImTextureStatus_Destroyed);
        }
    }

    // --- Input ---

    void FeedInput(ImGuiIO& _io)
    {
        // Lets ImGui release held keys when the window loses focus
        static bool s_focused = true;
        if (bool const focused = IsWindowFocused(); focused != s_focused)
        {
            s_focused = focused;
            _io.AddFocusEvent(focused);
        }

        Vector2 const mouse = GetMousePosition();
        _io.AddMousePosEvent(mouse.x, mouse.y);

        constexpr MouseButton buttons[] = { MOUSE_BUTTON_LEFT, MOUSE_BUTTON_RIGHT, MOUSE_BUTTON_MIDDLE };
        for (int i = 0; i < 3; ++i)
        {
            if (IsMouseButtonPressed(buttons[i]))  _io.AddMouseButtonEvent(i, true);
            if (IsMouseButtonReleased(buttons[i])) _io.AddMouseButtonEvent(i, false);
        }

        Vector2 const wheel = GetMouseWheelMoveV();
        if (wheel.x != 0.0f || wheel.y != 0.0f)
            _io.AddMouseWheelEvent(wheel.x, wheel.y);

        _io.AddKeyEvent(ImGuiMod_Ctrl,  IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL));
        _io.AddKeyEvent(ImGuiMod_Shift, IsKeyDown(KEY_LEFT_SHIFT)   || IsKeyDown(KEY_RIGHT_SHIFT));
        _io.AddKeyEvent(ImGuiMod_Alt,   IsKeyDown(KEY_LEFT_ALT)     || IsKeyDown(KEY_RIGHT_ALT));
        _io.AddKeyEvent(ImGuiMod_Super, IsKeyDown(KEY_LEFT_SUPER)   || IsKeyDown(KEY_RIGHT_SUPER));

        for (KeyMap const& key : c_keys)
        {
            if (IsKeyPressed(key.rl))  _io.AddKeyEvent(key.im, true);
            if (IsKeyReleased(key.rl)) _io.AddKeyEvent(key.im, false);
        }

        while (int const c = GetCharPressed())
            _io.AddInputCharacter(static_cast<unsigned int>(c));
    }

    // --- Rendering ---

    void Vertex(ImDrawVert const& _v)
    {
        ImU32 const c = _v.col;   // ImGui packs as ABGR
        rlColor4ub(static_cast<unsigned char>(c), static_cast<unsigned char>(c >> 8),
                   static_cast<unsigned char>(c >> 16), static_cast<unsigned char>(c >> 24));
        rlTexCoord2f(_v.uv.x, _v.uv.y);
        rlVertex2f(_v.pos.x, _v.pos.y);
    }

    void RenderDrawData(ImDrawData* _data)
    {
        if (_data->Textures)
            for (ImTextureData* tex : *_data->Textures)
                if (tex->Status != ImTextureStatus_OK)
                    HandleTexture(tex);

        rlDrawRenderBatchActive();
        rlDisableBackfaceCulling();

        ImVec2 const clipOff = _data->DisplayPos;
        int const    screenH = GetScreenHeight();

        for (ImDrawList const* list : _data->CmdLists)
        {
            for (ImDrawCmd const& cmd : list->CmdBuffer)
            {
                if (cmd.UserCallback)
                {
                    if (cmd.UserCallback != ImDrawCallback_ResetRenderState)
                        cmd.UserCallback(list, &cmd);
                    continue;
                }

                ImVec2 const clipMin = { cmd.ClipRect.x - clipOff.x, cmd.ClipRect.y - clipOff.y };
                ImVec2 const clipMax = { cmd.ClipRect.z - clipOff.x, cmd.ClipRect.w - clipOff.y };
                if (clipMax.x <= clipMin.x || clipMax.y <= clipMin.y)
                    continue;

                // Scissor is in GL coordinates (origin bottom-left). Flush first: it applies to the whole batch.
                rlDrawRenderBatchActive();
                rlEnableScissorTest();
                rlScissor(static_cast<int>(clipMin.x), screenH - static_cast<int>(clipMax.y),
                          static_cast<int>(clipMax.x - clipMin.x), static_cast<int>(clipMax.y - clipMin.y));

                unsigned int const texId = static_cast<unsigned int>(cmd.GetTexID());

                rlBegin(RL_TRIANGLES);
                rlSetTexture(texId);
                for (unsigned int i = 0; i + 3 <= cmd.ElemCount; i += 3)
                {
                    if (rlCheckRenderBatchLimit(3))   // batch was flushed: restart it
                    {
                        rlBegin(RL_TRIANGLES);
                        rlSetTexture(texId);
                    }
                    for (unsigned int k = 0; k < 3; ++k)
                    {
                        ImDrawIdx const idx = list->IdxBuffer[static_cast<int>(cmd.IdxOffset + i + k)];
                        Vertex(list->VtxBuffer[static_cast<int>(cmd.VtxOffset + idx)]);
                    }
                }
                rlEnd();
            }
        }

        rlDrawRenderBatchActive();
        rlSetTexture(0);
        rlDisableScissorTest();
        rlEnableBackfaceCulling();
    }
}

void ImGuiLayer::Init()
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();

    ImGuiIO& io = ImGui::GetIO();
    io.BackendPlatformName = "confluence_raylib";
    io.BackendRendererName = "confluence_rlgl";
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    io.ConfigFlags  |= ImGuiConfigFlags_NavEnableKeyboard;
    io.IniFilename   = nullptr;   // don't write imgui.ini next to the exe

    ImGuiPlatformIO& platformIo = ImGui::GetPlatformIO();
    platformIo.Platform_GetClipboardTextFn = [](ImGuiContext*) -> char const* { return GetClipboardText(); };
    platformIo.Platform_SetClipboardTextFn = [](ImGuiContext*, char const* _text) { SetClipboardText(_text); };
}

void ImGuiLayer::Shutdown()
{
    for (ImTextureData* tex : ImGui::GetPlatformIO().Textures)
    {
        if (tex->RefCount == 1)
        {
            tex->SetStatus(ImTextureStatus_WantDestroy);
            tex->UnusedFrames = 1;
            HandleTexture(tex);
        }
    }
    ImGui::DestroyContext();
}

void ImGuiLayer::BeginFrame()
{
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(GetScreenWidth()), static_cast<float>(GetScreenHeight()));
    float const dt = GetFrameTime();
    io.DeltaTime   = dt > 0.0f ? dt : 1.0f / 60.0f;

    FeedInput(io);
    ImGui::NewFrame();
}

void ImGuiLayer::EndFrame()
{
    ImGui::Render();
    RenderDrawData(ImGui::GetDrawData());
}
