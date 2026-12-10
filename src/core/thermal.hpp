#pragma once

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "core/geometry.hpp"

namespace bpack {

// Heat conduction in the 2D slab (finite volumes, one node = dx * dx * thickness).
// Energy balance of node i:
//   C_i dT_i/dt = sum_j G_ij (T_j - T_i) - G_cool (T_i - T_plate) + q_i
// C_i     heat capacity of the node [J/K]
// G_ij    conductance to a neighbour [W/K] = k_face * thickness (area dx*thickness, distance dx),
//         k_face = harmonic mean of the two conductivities (correct for a cell/potting interface)
// G_cool  conductance to the cold plate under the node [W/K] = h * dx^2
// q_i     heat generated in the node [W]
// In matrix form: C dT/dt = -(K + G_cool I) T + q + G_cool T_plate, with K sparse, symmetric.
class ThermalModel {
public:
    ThermalModel(const Grid& grid, const Params& p);

    void set_cooling(double h_w_m2k, double t_plate_c);

    // One backward (implicit) Euler step of length dt [s]:
    //   (C/dt + K + G_cool I) T_new = C/dt T_old + q + G_cool T_plate
    // Stable for any dt. The matrix depends only on dt and cooling, so it is factorized once
    // (sparse Cholesky, LDL^T) and each further step is only a forward/back substitution.
    void step(Eigen::VectorXd& t, const Eigen::VectorXd& q, double dt);

    // Steady state for constant heat sources q: (K + G_cool I) T = q + G_cool T_plate.
    Eigen::VectorXd steady(const Eigen::VectorXd& q);

    const Eigen::VectorXd& capacity() const { return cap_; }
    const Eigen::SparseMatrix<double>& conduction() const { return k_; }
    double cooling_conductance() const { return g_cool_; }
    double plate_temperature() const { return t_plate_; }

private:
    void factorize(double dt);  // dt <= 0 means steady state

    double dx_ = 0.0;
    Eigen::SparseMatrix<double> k_;
    Eigen::VectorXd cap_;
    double g_cool_ = 0.0;
    double t_plate_ = 0.0;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver_;
    bool factorized_ = false;
    double factored_dt_ = 0.0;
};

}  // namespace bpack
