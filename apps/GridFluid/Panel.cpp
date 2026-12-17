#include "Panel.h"

#include <algorithm>

#include <imgui.h>
#include <raylib.h>

#include "StrouhalProbe.h"

namespace
{
    constexpr float kMinSorWeight = 1.0f;     // 1 = Gauss-Seidel
    constexpr float kMaxSorWeight = 1.95f;    // le solveur refuse >= 2

    ImVec4 const kWarningColor = ImVec4(1.0f, 0.7f, 0.2f, 1.0f);

    // Réglages pour étudier le solveur, et diagnostics
    void DrawAdvancedSettings(Config& _config, Stats const& _stats)
    {
        ImGui::SeparatorText("Horloge");
        ImGui::SliderFloat("dt", &_config.dt, 0.01f, 0.5f);
        ImGui::SliderFloat("Pas / s", &_config.stepsPerSec, 10.0f, 240.0f, "%.0f");

        ImGui::SeparatorText("Solveur");
        ImGui::SliderFloat("Diffusion", &_config.solver.diffusion, 0.0f, 0.001f, "%.5f");
        ImGui::SliderInt("Iterations", &_config.solver.iterations, 1, 100);

        int linear = static_cast<int>(_config.solver.linearSolver);
        if (ImGui::Combo("Solveur", &linear, "Jacobi\0Red-Black Gauss-Seidel\0"))
            _config.solver.linearSolver = static_cast<LinearSolver>(linear);

        // Jacobi sur-relaxé diverge : le poids ne s'applique qu'au rouge-noir
        if (_config.solver.linearSolver == LinearSolver::RedBlackGaussSeidel)
            ImGui::SliderFloat("SOR (w)", &_config.solver.sorWeight, kMinSorWeight, kMaxSorWeight, "%.2f", ImGuiSliderFlags_AlwaysClamp);

        ImGui::Checkbox("Advection MacCormack", &_config.solver.macCormack);

        ImGui::SeparatorText("Parallelisme");
        ImGui::Checkbox("Parallele", &_config.parallel);
        ImGui::BeginDisabled(!_config.parallel);
        ImGui::SliderInt("Threads", &_config.threads, 1, std::min(kMaxThreads, HardwareThreads()), "%d", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SliderInt("Bandes / thread", &_config.bandsPerThread, 1, 16);
        ImGui::EndDisabled();

        if (_config.smokeColor != SmokeColor::Density)
            ImGui::SeparatorText("Echelle des couleurs");
        if (_config.smokeColor == SmokeColor::Velocity)
            ImGui::SliderFloat("Vitesse max", &_config.maxSpeed, 0.01f, 5.0f, "%.2f", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
        else if (_config.smokeColor == SmokeColor::Vorticity)
            ImGui::SliderFloat("Rotation max", &_config.maxVorticity, 0.1f, 100.0f, "%.1f", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);

        ImGui::SeparatorText("Diagnostics");
        ImGui::Text("Pire pas : %.3f ms", _stats.stepMsPeak);
        ImGui::Text("Masse : %.2f", _stats.mass);
        ImGui::Text("max |div| interieur : %.4f", _stats.maxDivergence);
    }

    void DrawSceneSettings(Config& _config)
    {
        // Les changements de scène et de taille sont appliqués par GridFluidApp::UpdateScene
        int scene = static_cast<int>(_config.scene);
        if (ImGui::Combo("Scene", &scene, "Boite fermee\0Vortex shedding\0"))
        {
            _config.scene = static_cast<Scene>(scene);
            _config.smokeColor = SmokeColor::Density; // les deux couleurs de fumée ne se voient que dans ce mode
        }
        if (_config.scene == Scene::VortexShedding)
            ImGui::SliderFloat("Entree", &_config.inflowSpeed, 0.05f, 0.5f, "%.2f", ImGuiSliderFlags_AlwaysClamp);

        if (ImGui::Combo("Grille N", &_config.gridIndex, kGridNames))
            _config.ApplyParallelPreset(); // remplace les réglages manuels : l'optimum dépend de la taille

        ImGui::SliderFloat("Viscosite", &_config.solver.viscosity, 0.0f, 0.001f, "%.5f");
    }

    void DrawInteraction(Config& _config, PanelActions& _actions)
    {
        ImGui::SeparatorText("Interaction");
        if (ImGui::RadioButton("Fluide", _config.tool == Tool::Fluid))
            _config.tool = Tool::Fluid;
        ImGui::SameLine();
        if (ImGui::RadioButton("Obstacles", _config.tool == Tool::Obstacle))
            _config.tool = Tool::Obstacle;

        if (_config.tool == Tool::Fluid)
            ImGui::TextDisabled("Gauche : colorant + force   Droit : force");
        else
            ImGui::TextDisabled("Gauche : poser   Droit : effacer");

        ImGui::SliderFloat("Force", &_config.force, 0.0f, 20.0f, "%.0f");
        ImGui::SliderFloat("Source", &_config.source, 0.0f, 500.0f, "%.0f");
        ImGui::SliderInt("Pinceau", &_config.brushRadius, 0, 10);
        ImGui::Checkbox("Pause", &_config.paused);
        ImGui::SameLine();
        _actions.reset = ImGui::Button("Reinitialiser");
    }

    void DrawDisplaySettings(Config& _config)
    {
        ImGui::SeparatorText("Affichage");
        int smokeColor = static_cast<int>(_config.smokeColor);
        if (ImGui::Combo("Couleur", &smokeColor, "Densite\0Vitesse\0Vorticite\0"))
            _config.smokeColor = static_cast<SmokeColor>(smokeColor);
        ImGui::Checkbox("Fleches", &_config.showVelocity);
    }

    void DrawObstacleButtons(Stats const& _stats, PanelActions& _actions)
    {
        ImGui::SeparatorText("Obstacles");
        _actions.addCylinder = ImGui::Button("Cylindre");
        ImGui::SameLine();
        _actions.addWall = ImGui::Button("Mur");
        ImGui::SameLine();
        _actions.clearObstacles = ImGui::Button("Tout effacer");
        if (_stats.thinObstacleCells > 0)
            ImGui::TextColored(kWarningColor, "%d cellule(s) trop fine(s) : fuites", _stats.thinObstacleCells);
    }

    void DrawMeasures(Config const& _config, Stats const& _stats)
    {
        ImGui::SeparatorText("Mesures");
        ImGui::Text("%d FPS   %.3f ms / pas", GetFPS(), _stats.stepMs);
        if (_stats.lateFrames > 0)
            ImGui::TextColored(kWarningColor, "Retard : %d image(s), %.0f ms perdus", _stats.lateFrames, _stats.lostMs);
        if (_config.scene == Scene::VortexShedding)
        {
            if (_stats.strouhal > 0.0f)
                ImGui::Text("Strouhal : %.3f (attendu ~0.2)", _stats.strouhal);
            else
                ImGui::TextDisabled("Strouhal : mesure %d/%d", _stats.strouhalPeriods, StrouhalProbe::kPeriods);
        }
    }
}

PanelActions DrawPanel(Config& _config, Stats const& _stats)
{
    PanelActions actions;

    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(320.0f, 0.0f), ImGuiCond_Always);
    ImGui::Begin("Stable Fluids", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);

    DrawSceneSettings(_config);
    DrawInteraction(_config, actions);
    DrawDisplaySettings(_config);
    DrawObstacleButtons(_stats, actions);
    DrawMeasures(_config, _stats);

    actions.diagnosticsVisible = ImGui::CollapsingHeader("Avance");
    if (actions.diagnosticsVisible)
        DrawAdvancedSettings(_config, _stats);

    ImGui::End();
    return actions;
}
