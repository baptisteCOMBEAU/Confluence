#ifndef GRID_SOLVER_H_INCLUDED
#define GRID_SOLVER_H_INCLUDED

#include <vector>

#include "grid/FluidGrid.h"

class BandDispatcher;

enum class LinearSolver
{
    Jacobi, // src -> dst (swap)
    RedBlackGaussSeidel, // deux demi-passes (rouge / noir)
};

struct SolverParams
{
    float viscosity = 0.0f;
    float diffusion = 0.0f;
    int iterations = 20;
    LinearSolver linearSolver = LinearSolver::RedBlackGaussSeidel;
};

// Type de condition aux limites appliquée aux cellules fantômes
enum class Boundary
{
    Scalar, // copie sa voisine (densité, pression)
    VelocityX, // composante normale aux parois verticales annulée
    VelocityY, // composante normale aux parois horizontales annulée
};

class Solver
{
public:
    explicit Solver(BandDispatcher& _dispatcher);

    // Consomme les sources
    void Step(FluidGrid& _grid, SolverParams const& _params, float _dt);

    void Project(FluidGrid& _grid, SolverParams const& _params);

    static float MaxDivergence(FluidGrid const& _grid, int _margin = 0);

private:
    void VelocityStep(FluidGrid& _grid, SolverParams const& _params, float _dt);
    void DensityStep(FluidGrid& _grid, SolverParams const& _params, float _dt);

    // u += dt * u0 et v += dt * v0 en une seule synchro
    void AddVelocitySources(FluidGrid& _grid, float _dt);
    void AddSource(FluidGrid const& _grid, std::vector<float>& _x, std::vector<float> const& _source, float _dt);

    void Diffuse(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                 std::vector<float> const& _x0, float _coefficient, float _dt);

    // Advecte u0 / v0 par eux-mêmes vers u / v 
    void AdvectVelocity(FluidGrid& _grid, float _dt);

    void Advect(FluidGrid const& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0,
                std::vector<float> const& _u, std::vector<float> const& _v, float _dt);

    // Projection de (grid.u, grid.v), pression dans grid.p
    void ProjectVelocity(FluidGrid& _grid, SolverParams const& _params);

    // Poisson pour la pression
    void SolvePressure(FluidGrid& _grid, SolverParams const& _params);

    // Diffusion implicite : (1 + 4a) x - a * somme des voisines = x0
    void LinearSolve(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                     std::vector<float> const& _x0, float _a, float _c);

    // Remet u0, v0 et dens0 à zéro en une seule synchronisation
    void ClearSources(FluidGrid& _grid);

    // Obstacles puis bords extérieurs
    static void SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x);

    // Bords extérieurs seulement (fantômes et coins)
    static void SetOuterBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x);

    // Réécrit les cellules solides à partir de leurs voisines fluides
    static void SetObstacleBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x);

    BandDispatcher& m_dispatcher;
};

#endif // !GRID_SOLVER_H_INCLUDED
