#ifndef GRID_FLUID_APP_H_INCLUDED
#define GRID_FLUID_APP_H_INCLUDED

#include <memory>

#include "AppConfig.h"
#include "DensityTexture.h"
#include "Panel.h"
#include "SimulationContext.h"
#include "StrouhalProbe.h"
#include "Viewport.h"
#include "grid/FluidGrid.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

class GridFluidApp
{
public:
    GridFluidApp();

    // Bloque jusqu'à la fermeture de la fenêtre
    void Run();

private:
    // RAII : le contexte ImGui est détruit avant la fenêtre, même en cas d'exception.
    struct ImGuiScope
    {
        ImGuiScope() { ImGuiLayer::Init(); }
        ~ImGuiScope() { ImGuiLayer::Shutdown(); }

        ImGuiScope(ImGuiScope const&) = delete;
        ImGuiScope& operator=(ImGuiScope const&) = delete;
    };

    void RunFrame();

    // Reconstruit ou réinitialise la grille si la scène, la taille ou le panneau le demandent
    void UpdateScene(PanelActions const& _actions);
    void RebuildGrid();
    // Après un changement brutal des champs : repart sans temps en attente ni mesure périmée
    void RestartClock();

    void ApplyObstacleActions(PanelActions const& _actions);
    void ApplyMouse(Viewport const& _view);

    // Horloge à pas fixe : l'accumulateur convertit le temps réel en un nombre entier de pas
    void AdvanceSimulation(float _frameTime);
    void StepOnce();

    void UpdateStats(float _frameTime, bool _diagnosticsVisible);
    void Render(Viewport const& _view);

    // Durée réelle d'un pas, en secondes
    float Tick() const { return 1.0f / m_config.stepsPerSec; }

    // La fenêtre d'abord : ImGui et la texture ont besoin de son contexte graphique
    Window     m_window;
    ImGuiScope m_imgui;

    Config                     m_config;
    Scene                      m_scene; // scène construite dans m_grid, à comparer à m_config.scene
    SimulationContext          m_context;
    std::unique_ptr<FluidGrid> m_grid;

    PreviousDensity m_previousDens;
    DensityTexture  m_texture;

    float         m_accumulator = 0.0f;
    Stats         m_stats;
    StrouhalProbe m_probe;

    // Fenêtre d'une seconde pour le pire temps de pas
    float m_peakWindowTime = 0.0f;
    float m_peakWindowMax = 0.0f;
};

#endif // !GRID_FLUID_APP_H_INCLUDED
