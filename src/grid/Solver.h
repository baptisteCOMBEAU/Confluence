#ifndef GRID_SOLVER_H_INCLUDED
#define GRID_SOLVER_H_INCLUDED

#include <vector>

#include "grid/FluidGrid.h"

class BandDispatcher;

enum class LinearSolver
{
    Jacobi, // src -> dst, swap après la barrière
    RedBlackGaussSeidel, // deux demi-passes en place (rouge puis noir)
};

struct SolverParams
{
    float viscosity = 0.0f;
    float diffusion = 0.0f;
    int iterations = 20;
    LinearSolver linearSolver = LinearSolver::RedBlackGaussSeidel;
};

// Type de condition aux limites appliquée aux cellules fantômes.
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

    // Rend (u, v) à divergence nulle. Utilise u0 / v0 comme tampons
    void Project(FluidGrid& _grid, SolverParams const& _params);
     
    // Renvoie la divergence maximale sur l'intérieur de la grille + marge
    static float MaxDivergence(FluidGrid const& _grid, int _margin = 0);

private:
    void VelocityStep(FluidGrid& _grid, SolverParams const& _params, float _dt);
    void DensityStep(FluidGrid& _grid, SolverParams const& _params, float _dt);

    void AddSource(FluidGrid const& _grid, std::vector<float>& _x, std::vector<float> const& _source, float _dt);

    void Diffuse(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                 std::vector<float> const& _x0, float _coefficient, float _dt);

    void Advect(FluidGrid const& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0,
                std::vector<float> const& _u, std::vector<float> const& _v, float _dt);

    void Project(FluidGrid& _grid, SolverParams const& _params, std::vector<float>& _u, std::vector<float>& _v,
                 std::vector<float>& _p, std::vector<float>& _div);

    void LinearSolve(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                     std::vector<float> const& _x0, float _a, float _c);

    void Fill(FluidGrid const& _grid, std::vector<float>& _x, float _value);

    // Obstacles puis bords extérieurs
    static void SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x);

    // Réécrit les cellules solides à partir de leurs voisines fluides
    static void SetObstacleBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x);

    BandDispatcher& m_dispatcher;
};

#endif // !GRID_SOLVER_H_INCLUDED
