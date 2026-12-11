#pragma once

#include <vector>

#include <Eigen/Dense>

#include "core/geometry.hpp"
#include "core/params.hpp"
#include "core/thermal.hpp"

namespace bpack {

struct CellState {
    double t_mean_c = 0.0;
    double resistance_ohm = 0.0;
    double current_a = 0.0;
    double power_w = 0.0;  // Joule heat I^2 R
    bool weak = false;
};

// Summary of the module at one moment.
struct Snapshot {
    double time_s = 0.0;
    double t_max_c = 0.0;       // hottest grid node
    double cell_t_min_c = 0.0;  // coolest / hottest cell (cell mean temperature)
    double cell_t_max_c = 0.0;
    double cell_i_min_a = 0.0;
    double cell_i_max_a = 0.0;
    double heat_w = 0.0;        // total Joule heat of the module
};

// Constant-current charging (or discharging) of the module, electro-thermally coupled:
// temperature -> cell resistance -> current split -> I^2 R heat -> temperature.
class Simulation {
public:
    explicit Simulation(const Params& p = Params{});

    void reset();             // time 0, uniform initial temperature; settings are kept
    void step(double dt_s);   // advance the transient by dt
    // Go back to a recorded temperature field and time (e.g. to replay "what if" from there).
    void restore(const Eigen::VectorXd& temperature, double time_s);
    int solve_steady(int max_iter = 200, double tol_c = 1e-8);  // returns iterations used

    void set_c_rate(double c_rate);
    double c_rate() const { return c_rate_; }
    void set_cooling(double h_w_m2k);
    double cooling() const { return h_; }
    void set_weak(int cell, bool weak);
    void toggle_weak(int cell) { set_weak(cell, !weak_.at(cell)); }
    bool is_weak(int cell) const { return weak_.at(cell); }
    std::vector<bool> weak_cells() const { return weak_; }

    double group_current() const;  // current through each series group [A]
    double time() const { return time_; }
    const Params& params() const { return p_; }
    const Grid& grid() const { return grid_; }
    const Eigen::VectorXd& temperature() const { return t_; }
    const std::vector<CellState>& cells() const { return cells_; }
    Snapshot snapshot() const;

private:
    void update_cells();
    Eigen::VectorXd heat_sources() const;

    Params p_;
    Grid grid_;
    ThermalModel thermal_;
    Eigen::VectorXd t_;
    std::vector<CellState> cells_;
    std::vector<bool> weak_;
    double c_rate_ = 2.0;
    double h_ = 0.0;
    double time_ = 0.0;
};

}  // namespace bpack
