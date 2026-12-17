#ifndef VELOCITY_ARROWS_H_INCLUDED
#define VELOCITY_ARROWS_H_INCLUDED

#include "Viewport.h"
#include "grid/FluidGrid.h"

// Dessinées au prochain Draw::Flush2D
void SubmitVelocityArrows(FluidGrid const& _grid, Viewport const& _view);

#endif // !VELOCITY_ARROWS_H_INCLUDED
