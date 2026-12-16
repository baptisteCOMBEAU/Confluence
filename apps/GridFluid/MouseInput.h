#ifndef MOUSE_INPUT_H_INCLUDED
#define MOUSE_INPUT_H_INCLUDED

#include "AppConfig.h"
#include "Viewport.h"
#include "grid/FluidGrid.h"

// Sans effet quand la souris est sur le panneau ImGui

// Gauche : colorant + force, droit : force
void ApplyFluidInput(FluidGrid& _grid, Config const& _config, Viewport const& _view);

// Pose (gauche) ou efface (droit) des obstacles le long du segment parcouru par la souris depuis l'image précédente
void ApplyObstacleInput(FluidGrid& _grid, Config const& _config, Viewport const& _view);

#endif // !MOUSE_INPUT_H_INCLUDED
