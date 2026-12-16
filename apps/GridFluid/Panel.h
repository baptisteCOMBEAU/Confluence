#ifndef PANEL_H_INCLUDED
#define PANEL_H_INCLUDED

#include "AppConfig.h"

struct Stats
{
    float  stepMs = 0.0f;
    float  stepMsPeak = 0.0f;   // pire pas sur la dernière seconde (la moyenne lissée cache les pics)
    int    lateFrames = 0;      // images où la simulation n'a pas suivi le temps réel
    float  lostMs = 0.0f;   // temps simulé abandonné au total
    double mass = 0.0;
    float  maxDivergence = 0.0f;
    int    thinObstacleCells = 0;
    float  strouhal = 0.0f;   // 0 = pas encore mesuré
    int    strouhalPeriods = 0;
};

// Actions demandées par le panneau, appliquées après sa construction
struct PanelActions
{
    bool reset = false; // efface les champs, garde les obstacles
    bool clearObstacles = false;
    bool addCylinder = false;
    bool addWall = false;
    bool diagnosticsVisible = false; // sinon, inutile de calculer la masse et la divergence
};

// Modifie _config directement ; le reste est renvoyé sous forme d'actions
PanelActions DrawPanel(Config& _config, Stats const& _stats);

#endif // !PANEL_H_INCLUDED
