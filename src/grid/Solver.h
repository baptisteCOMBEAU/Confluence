#ifndef GRID_SOLVER_H_INCLUDED
#define GRID_SOLVER_H_INCLUDED

#include <vector>

#include "grid/BoundaryConditions.h"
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
    // Sur-relaxation (SOR) de la pression
    float sorWeight = 1.0f;
    // Advection de MacCormack corrige l'erreur du semi-lagrangien par un aller-retour
    bool macCormack = false;
};

class Solver
{
public:
    explicit Solver(BandDispatcher& _dispatcher);

    // Consomme les sources
    void Step(FluidGrid& _grid, SolverParams const& _params, float _dt);

    void Project(FluidGrid& _grid, SolverParams const& _params);

    // Max |div| des cellules fluides, flux par face (exacte sur grille MAC, parois et obstacles compris)
    static float MaxDivergence(FluidGrid const& _grid, int _margin = 0);

private:
    void VelocityStep(FluidGrid& _grid, SolverParams const& _params, float _dt);
    void DensityStep(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _dens,
                     std::vector<float>& _dens0, float _dt);

    // u += dt * u0 et v += dt * v0 en une seule synchro
    void AddVelocitySources(FluidGrid& _grid, float _dt);
    void AddSource(FluidGrid const& _grid, std::vector<float>& _x, std::vector<float> const& _source, float _dt);

    void Diffuse(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                 std::vector<float> const& _x0, float _coefficient, float _dt);

    // Advecte les faces u0 / v0 par elles-mêmes vers u / v
    void AdvectVelocity(FluidGrid& _grid, SolverParams const& _params, float _dt);

    void Advect(FluidGrid const& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0,
                std::vector<float> const& _u, std::vector<float> const& _v, float _dt);

    // Seconde passe de MacCormack, après l'advection semi-lagrangienne de _d0 vers _d (bords à jour)
    // Utilisent scratch (et div pour la vitesse, recalculé par la projection suivante) comme destination
    void CorrectAdvectedVelocity(FluidGrid& _grid, float _dt);
    void CorrectAdvectedScalar(FluidGrid& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0, float _dt);

    // Projection de (grid.u, grid.v), pression dans grid.p
    void ProjectVelocity(FluidGrid& _grid, SolverParams const& _params);

    // Diffusion implicite : (1 + 4a) x - a * somme des voisines = x0
    void LinearSolve(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                     std::vector<float> const& _x0, float _a, float _c);

    // Remet u0, v0 et les sources de densité à zéro en une seule synchro
    void ClearSources(FluidGrid& _grid);

    BandDispatcher& m_dispatcher;
};

#endif // !GRID_SOLVER_H_INCLUDED
