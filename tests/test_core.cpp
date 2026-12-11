#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <vector>

#include <gtest/gtest.h>

#include "core/electric.hpp"
#include "core/geometry.hpp"
#include "core/output.hpp"
#include "core/simulation.hpp"
#include "core/thermal.hpp"

using namespace bpack;

// ---------- electric ----------

TEST(Electric, CurrentDividerTwoCells) {
    // 1 group of 2 cells, 1 ohm and 2 ohm, 3 A: the 1-ohm cell takes 2 A, the 2-ohm cell 1 A.
    const auto i = split_currents({1.0, 2.0}, 1, 2, 3.0);
    EXPECT_NEAR(i[0], 2.0, 1e-12);
    EXPECT_NEAR(i[1], 1.0, 1e-12);
}

TEST(Electric, EqualCellsShareEquallyAndCurrentIsConserved) {
    const auto i = split_currents(std::vector<double>(12, 0.02), 2, 6, 30.0);
    for (double v : i) EXPECT_NEAR(v, 5.0, 1e-12);
}

TEST(Electric, ResistanceFollowsArrhenius) {
    CellParams p;
    EXPECT_NEAR(cell_resistance(p, p.t_ref_c), p.r_ref_ohm, 1e-15);
    EXPECT_LT(cell_resistance(p, 45.0), cell_resistance(p, 25.0));
    EXPECT_GT(cell_resistance(p, 5.0), cell_resistance(p, 25.0));
    p.arrhenius_b_k = 0.0;
    EXPECT_NEAR(cell_resistance(p, 60.0), p.r_ref_ohm, 1e-15);
}

// ---------- geometry ----------

// Relative error of the "staircase" circle area compared with pi r^2 (worst cell).
static double cell_area_error(double dx_m) {
    Params p;
    p.module.dx_m = dx_m;
    const Grid g = build_grid(p);
    const double area = M_PI * g.cell_radius * g.cell_radius;
    double worst = 0.0;
    for (const auto& nodes : g.nodes_of_cell)
        worst = std::max(worst, std::abs(nodes.size() * g.dx * g.dx / area - 1.0));
    return worst;
}

TEST(Geometry, CellLookupAndCount) {
    const Grid g = build_grid(Params{});
    EXPECT_EQ(g.n_cells(), 24);
    EXPECT_EQ(g.cell_at(g.cell_cx(7), g.cell_cy(7)), 7);
    EXPECT_EQ(g.cell_at(0.0005, 0.0005), -1);  // corner = potting
}

TEST(Geometry, CellAreaErrorShrinksWithFinerGrid) {
    const double e1 = cell_area_error(1.0e-3);
    const double e05 = cell_area_error(0.5e-3);
    const double e025 = cell_area_error(0.25e-3);
    EXPECT_LT(e1, 0.05);  // ~4% at the default 1 mm grid
    EXPECT_LT(e05, e1);
    EXPECT_LT(e025, e05);
    EXPECT_LT(e025, 0.01);
}

// ---------- thermal ----------

TEST(Thermal, UniformHeatingGivesAnalyticSteadyState) {
    // Same heat in every node and adiabatic walls: no conduction, every node at
    // T = T_plate + q / G_cool, even though cells and potting conduct differently.
    const Params p;
    const Grid g = build_grid(p);
    ThermalModel th(g, p);
    const double q = 0.01;
    const Eigen::VectorXd t = th.steady(Eigen::VectorXd::Constant(g.n_nodes(), q));
    const double expected = p.cooling.t_plate_c + q / th.cooling_conductance();
    EXPECT_NEAR(t.minCoeff(), expected, 1e-9);
    EXPECT_NEAR(t.maxCoeff(), expected, 1e-9);
}

TEST(Thermal, ImplicitStepConservesEnergy) {
    // Discrete balance of one backward Euler step:
    // sum C (T1 - T0) / dt = sum q - G_cool sum (T1 - T_plate)   (conduction sums to zero)
    const Params p;
    const Grid g = build_grid(p);
    ThermalModel th(g, p);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(g.n_nodes());
    for (int n : g.nodes_of_cell[5]) q[n] = 0.02;  // heat one cell only
    Eigen::VectorXd t0 = Eigen::VectorXd::Constant(g.n_nodes(), 30.0);
    Eigen::VectorXd t1 = t0;
    const double dt = 2.0;
    th.step(t1, q, dt);
    const double stored = (th.capacity().array() * (t1 - t0).array()).sum() / dt;
    const double cooled = th.cooling_conductance() * (t1.array() - th.plate_temperature()).sum();
    EXPECT_NEAR(stored, q.sum() - cooled, 1e-9 * q.sum());
}

// ---------- coupled simulation ----------

TEST(Simulation, IdenticalCellsGiveSymmetricTemperatures) {
    Simulation sim;
    sim.set_c_rate(3.0);
    for (int k = 0; k < 300; ++k) sim.step(1.0);
    const Grid& g = sim.grid();
    const auto& cells = sim.cells();
    for (int r = 0; r < g.rows; ++r) {
        for (int c = 0; c < g.cols; ++c) {
            const double t = cells[r * g.cols + c].t_mean_c;
            EXPECT_NEAR(t, cells[r * g.cols + (g.cols - 1 - c)].t_mean_c, 1e-9);
            EXPECT_NEAR(t, cells[(g.rows - 1 - r) * g.cols + c].t_mean_c, 1e-9);
        }
    }
    EXPECT_GT(sim.snapshot().t_max_c, 30.0);  // the module did heat up
}

TEST(Simulation, WeakCellCarriesLessCurrentOnlyInItsGroup) {
    Simulation sim;
    const int weak = 1 * 6 + 2;  // row 1, column 2
    sim.set_weak(weak, true);
    const auto& cells = sim.cells();
    const double nominal = sim.group_current() / sim.grid().cols;
    EXPECT_LT(cells[weak].current_a, nominal);
    EXPECT_GT(cells[weak + 1].current_a, nominal);  // its neighbours in the group take more
    EXPECT_NEAR(cells[0].current_a, nominal, 1e-12);  // other groups are unaffected
    double group_sum = 0.0;
    for (int c = 0; c < 6; ++c) group_sum += cells[6 + c].current_a;
    EXPECT_NEAR(group_sum, sim.group_current(), 1e-9);
}

TEST(Simulation, TransientApproachesSteadyState) {
    Simulation transient, steady;
    transient.set_c_rate(2.0);
    steady.set_c_rate(2.0);
    transient.set_weak(3, true);
    steady.set_weak(3, true);
    for (int k = 0; k < 400; ++k) transient.step(50.0);  // 20000 s >> time constant (~7 min)
    steady.solve_steady();
    EXPECT_LT((transient.temperature() - steady.temperature()).cwiseAbs().maxCoeff(), 1e-4);
}

TEST(Simulation, RestoreReplaysTheSameTrajectory) {
    Simulation a, b;
    for (int k = 0; k < 120; ++k) a.step(1.0);
    const Eigen::VectorXd saved = a.temperature();
    for (int k = 0; k < 60; ++k) a.step(1.0);
    b.restore(saved, 120.0);
    for (int k = 0; k < 60; ++k) b.step(1.0);
    EXPECT_DOUBLE_EQ(b.time(), a.time());
    EXPECT_LT((a.temperature() - b.temperature()).cwiseAbs().maxCoeff(), 1e-12);
}

// ---------- output ----------

TEST(Output, PngHasSignatureAndEndChunk) {
    Image img(3, 2);
    img.set(1, 1, {255, 0, 0});
    const std::string path = ::testing::TempDir() + "bpack_test.png";
    ASSERT_TRUE(write_png(path, img));
    std::ifstream f(path, std::ios::binary);
    const std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)), {});
    ASSERT_GT(bytes.size(), 20u);
    const unsigned char sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    for (int i = 0; i < 8; ++i) EXPECT_EQ(bytes[i], sig[i]);
    // IEND chunk always ends with the CRC AE 42 60 82.
    const unsigned char tail[4] = {0xAE, 0x42, 0x60, 0x82};
    for (int i = 0; i < 4; ++i) EXPECT_EQ(bytes[bytes.size() - 4 + i], tail[i]);
    std::remove(path.c_str());
}
