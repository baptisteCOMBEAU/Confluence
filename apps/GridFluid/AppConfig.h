#ifndef APP_CONFIG_H_INCLUDED
#define APP_CONFIG_H_INCLUDED

#include <algorithm>
#include <thread>

#include "grid/Solver.h"

// Taille de grille et découpage parallèle le plus rapide pour elle
struct GridPreset
{
    int cellsPerSide;
    int threads;
    int bandsPerThread;
};

// Mesuré en Release à 60 pas/s (rbgs, SOR 1.8, 20 itérations) sur un i7-12700KF (8 cœurs P + 4 E).
// Confluence-Bench-Grid mesure à la même cadence : les threads s'endorment entre deux pas,
// et leur réveil coûte plus qu'il ne rapporte sur les petites grilles
inline constexpr GridPreset kGridPresets[] = {
    { 128, 2, 1 },
    { 256, 3, 1 },
    { 512, 4, 1 },
};

// Même ordre que kGridPresets
inline constexpr char const* kGridNames = "128\0" "256\0" "512\0";

inline constexpr float kDefaultTunnelSpeed = 0.15f;
inline constexpr float kDefaultSorWeight = 1.8f;

// Limite du curseur Threads et de Confluence-Bench-Grid
inline constexpr int kMaxThreads = 8;

inline int HardwareThreads()
{
    return static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
}

enum class Tool
{
    Fluid,    // gauche = colorant + force, droit = force
    Obstacle, // gauche = poser, droit = effacer
};

enum class SmokeColor
{
    Density,   // dégradé selon la densité
    Velocity,  // teinte = vitesse, intensité = densité
    Vorticity, // rotation du fluide, avec ou sans fumée : rouge = horaire, bleu = antihoraire
};

enum class Scene
{
    Box,            // boîte fermée, interaction à la souris
    VortexShedding, // soufflerie : deux fumées rencontrent un disque
};

struct Config
{
    Scene        scene = Scene::Box;
    float        inflowSpeed = kDefaultTunnelSpeed; // VortexShedding seulement
    Tool         tool = Tool::Fluid;
    int          gridIndex = 0;
    float        dt = 0.1f;    // temps simulé par pas
    float        stepsPerSec = 60.0f;   // cadence réelle de l'horloge
    SolverParams solver = { .sorWeight = kDefaultSorWeight };
    bool         parallel = false;   // fixé par ApplyParallelPreset
    int          threads = 1;        // fixé par ApplyParallelPreset
    int          bandsPerThread = 1; // fixé par ApplyParallelPreset
    float        force = 5.0f;
    float        source = 80.0f;
    int          brushRadius = 1;
    bool         paused = false;
    bool         showVelocity = false;
    SmokeColor   smokeColor = SmokeColor::Density;
    float        maxSpeed = 0.5f;    // vitesse affichée en rouge en mode SmokeColor::Velocity
    float        maxVorticity = 5.0f;    // rotation affichée à pleine couleur en mode SmokeColor::Vorticity

    Config() { ApplyParallelPreset(); }

    int CellsPerSide() const { return kGridPresets[gridIndex].cellsPerSide; }

    // Découpage conseillé pour la taille de grille courante, borné par la machine
    void ApplyParallelPreset()
    {
        GridPreset const& preset = kGridPresets[gridIndex];
        threads = std::min(preset.threads, HardwareThreads());
        parallel = threads > 1;
        bandsPerThread = preset.bandsPerThread;
    }
};

#endif // !APP_CONFIG_H_INCLUDED
