#ifndef SCENES_H_INCLUDED
#define SCENES_H_INCLUDED

#include "grid/FluidGrid.h"

// Scène VortexShedding, longueurs en fraction du côté de la boîte
inline constexpr float kDiskX = 0.25f;
inline constexpr float kDiskDiameter = 0.12f;
inline constexpr float kProbeX = kDiskX + 2.5f * kDiskDiameter; // sonde du Strouhal, sur l'axe du disque

// Soufflerie : deux fumées rencontrent un disque. Remplace les obstacles
void SetupVortexShedding(FluidGrid& _grid, float _speed);

// Écoulement uniforme de départ, avec une petite poussée transverse derrière le disque : sans elle, le sillage
// resterait longtemps symétrique avant de se mettre à osciller
void StartTunnelFlow(FluidGrid& _grid, float _speed);

// Obstacles ajoutés par les boutons du panneau
void AddCylinderPreset(FluidGrid& _grid);
void AddWallPreset(FluidGrid& _grid);

#endif // !SCENES_H_INCLUDED
