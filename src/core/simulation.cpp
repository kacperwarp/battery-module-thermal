#include "core/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "core/electric.hpp"

namespace bpack {

Simulation::Simulation(const Params& p)
    : p_(p), grid_(build_grid(p)), thermal_(grid_, p), h_(p.cooling.h_w_m2k) {
    weak_.assign(grid_.n_cells(), false);
    reset();
}

void Simulation::reset() {
    time_ = 0.0;
    t_ = Eigen::VectorXd::Constant(grid_.n_nodes(), p_.initial_t_c);
    update_cells();
}

void Simulation::set_c_rate(double c_rate) {
    if (c_rate < 0.0) throw std::invalid_argument("set_c_rate: must be >= 0");
    c_rate_ = c_rate;
    update_cells();
}

void Simulation::set_cooling(double h_w_m2k) {
    h_ = h_w_m2k;
    thermal_.set_cooling(h_w_m2k, p_.cooling.t_plate_c);
}

void Simulation::set_weak(int cell, bool weak) {
    weak_.at(cell) = weak;
    update_cells();
}

double Simulation::group_current() const {
    // Each cell nominally carries c_rate * capacity; a parallel group has cols cells.
    return c_rate_ * p_.cell.capacity_ah * grid_.cols;
}

void Simulation::update_cells() {
    const int n_cells = grid_.n_cells();
    cells_.resize(n_cells);
    std::vector<double> resistances(n_cells);
    for (int c = 0; c < n_cells; ++c) {
        double sum = 0.0;
        for (int n : grid_.nodes_of_cell[c]) sum += t_[n];
        CellState& s = cells_[c];
        s.t_mean_c = sum / static_cast<double>(grid_.nodes_of_cell[c].size());
        s.weak = weak_[c];
        s.resistance_ohm =
            cell_resistance(p_.cell, s.t_mean_c) * (s.weak ? p_.module.weak_factor : 1.0);
        resistances[c] = s.resistance_ohm;
    }
    const std::vector<double> currents =
        split_currents(resistances, grid_.rows, grid_.cols, group_current());
    for (int c = 0; c < n_cells; ++c) {
        cells_[c].current_a = currents[c];
        cells_[c].power_w = currents[c] * currents[c] * cells_[c].resistance_ohm;
    }
}

Eigen::VectorXd Simulation::heat_sources() const {
    // The heat of a cell is spread evenly over its grid nodes.
    Eigen::VectorXd q = Eigen::VectorXd::Zero(grid_.n_nodes());
    for (int c = 0; c < grid_.n_cells(); ++c) {
        const double per_node = cells_[c].power_w / static_cast<double>(grid_.nodes_of_cell[c].size());
        for (int n : grid_.nodes_of_cell[c]) q[n] = per_node;
    }
    return q;
}

void Simulation::step(double dt_s) {
    // Currents use the temperature at the start of the step (explicit coupling); the heat
    // conduction itself is implicit. With steps of ~1 s and thermal time constants of minutes,
    // the lag is negligible.
    thermal_.step(t_, heat_sources(), dt_s);
    time_ += dt_s;
    update_cells();
}

void Simulation::restore(const Eigen::VectorXd& temperature, double time_s) {
    if (temperature.size() != grid_.n_nodes())
        throw std::invalid_argument("restore: wrong temperature size");
    t_ = temperature;
    time_ = time_s;
    update_cells();
}

int Simulation::solve_steady(int max_iter, double tol_c) {
    // Fixed-point (Picard) iteration: heat from the current temperatures -> new steady field.
    for (int it = 1; it <= max_iter; ++it) {
        Eigen::VectorXd t_new = thermal_.steady(heat_sources());
        const double change = (t_new - t_).cwiseAbs().maxCoeff();
        t_ = std::move(t_new);
        update_cells();
        if (!std::isfinite(change)) throw std::runtime_error("solve_steady: diverged");
        if (change < tol_c) return it;
    }
    throw std::runtime_error("solve_steady: no convergence");
}

Snapshot Simulation::snapshot() const {
    Snapshot s;
    s.time_s = time_;
    s.t_max_c = t_.maxCoeff();
    s.cell_t_min_c = s.cell_i_min_a = INFINITY;
    s.cell_t_max_c = s.cell_i_max_a = -INFINITY;
    for (const CellState& c : cells_) {
        s.cell_t_min_c = std::min(s.cell_t_min_c, c.t_mean_c);
        s.cell_t_max_c = std::max(s.cell_t_max_c, c.t_mean_c);
        s.cell_i_min_a = std::min(s.cell_i_min_a, c.current_a);
        s.cell_i_max_a = std::max(s.cell_i_max_a, c.current_a);
        s.heat_w += c.power_w;
    }
    return s;
}

}  // namespace bpack
