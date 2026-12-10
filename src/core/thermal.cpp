#include "core/thermal.hpp"

#include <stdexcept>
#include <vector>

namespace bpack {

ThermalModel::ThermalModel(const Grid& grid, const Params& p) : dx_(grid.dx) {
    const int n = grid.n_nodes();
    const double thickness = p.cell.length_m;

    std::vector<double> k(n);
    cap_.resize(n);
    for (int i = 0; i < n; ++i) {
        const bool in_cell = grid.cell_of_node[i] >= 0;
        k[i] = in_cell ? p.cell.k_w_mk : p.module.filler_k_w_mk;
        const double rho_cp = in_cell ? p.cell.rho_cp_j_m3k : p.module.filler_rho_cp_j_m3k;
        cap_[i] = rho_cp * dx_ * dx_ * thickness;
    }

    // Each pair of neighbours adds a 2x2 block [g -g; -g g]; duplicates are summed.
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(static_cast<size_t>(8) * n);
    auto link = [&](int a, int b) {
        const double k_face = 2.0 * k[a] * k[b] / (k[a] + k[b]);
        const double g = k_face * thickness;
        triplets.emplace_back(a, a, g);
        triplets.emplace_back(b, b, g);
        triplets.emplace_back(a, b, -g);
        triplets.emplace_back(b, a, -g);
    };
    for (int j = 0; j < grid.ny; ++j) {
        for (int i = 0; i < grid.nx; ++i) {
            if (i + 1 < grid.nx) link(grid.node(i, j), grid.node(i + 1, j));
            if (j + 1 < grid.ny) link(grid.node(i, j), grid.node(i, j + 1));
        }
    }
    // The outer walls are adiabatic: no extra terms, heat leaves only through the cold plate.
    k_.resize(n, n);
    k_.setFromTriplets(triplets.begin(), triplets.end());

    set_cooling(p.cooling.h_w_m2k, p.cooling.t_plate_c);
}

void ThermalModel::set_cooling(double h_w_m2k, double t_plate_c) {
    if (h_w_m2k < 0.0) throw std::invalid_argument("set_cooling: h must be >= 0");
    g_cool_ = h_w_m2k * dx_ * dx_;
    t_plate_ = t_plate_c;
    factorized_ = false;
}

void ThermalModel::factorize(double dt) {
    if (factorized_ && dt == factored_dt_) return;
    Eigen::SparseMatrix<double> a = k_;
    for (int i = 0; i < a.rows(); ++i)
        a.coeffRef(i, i) += g_cool_ + (dt > 0.0 ? cap_[i] / dt : 0.0);
    solver_.compute(a);
    if (solver_.info() != Eigen::Success)
        throw std::runtime_error("ThermalModel: factorization failed (no cooling in steady state?)");
    factorized_ = true;
    factored_dt_ = dt;
}

void ThermalModel::step(Eigen::VectorXd& t, const Eigen::VectorXd& q, double dt) {
    if (!(dt > 0.0)) throw std::invalid_argument("ThermalModel::step: dt must be > 0");
    factorize(dt);
    const Eigen::VectorXd rhs =
        (cap_.array() / dt * t.array() + q.array() + g_cool_ * t_plate_).matrix();
    t = solver_.solve(rhs);
}

Eigen::VectorXd ThermalModel::steady(const Eigen::VectorXd& q) {
    if (!(g_cool_ > 0.0)) throw std::runtime_error("ThermalModel::steady: needs cooling (h > 0)");
    factorize(0.0);
    const Eigen::VectorXd rhs = (q.array() + g_cool_ * t_plate_).matrix();
    return solver_.solve(rhs);
}

}  // namespace bpack
