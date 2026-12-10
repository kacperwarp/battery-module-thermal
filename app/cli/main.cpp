// Command-line runner: one charging scenario -> temperature map (PNG) + CSV files.
//
//   bpack_sim [--c-rate 2] [--minutes 15] [--h 500] [--weak ROW,COL]... [--dt 1]
//             [--dx-mm 1] [--steady] [--out results/run]

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "core/output.hpp"
#include "core/simulation.hpp"

namespace {

void usage() {
    std::cout << "usage: bpack_sim [--c-rate C] [--minutes M] [--h W/m2K] [--weak ROW,COL]...\n"
                 "                 [--dt S] [--dx-mm MM] [--steady] [--out DIR]\n";
}

}  // namespace

int main(int argc, char** argv) {
    double c_rate = 2.0, minutes = 15.0, h = 500.0, dt = 1.0, dx_mm = 1.0;
    bool steady = false;
    std::string out = "results/run";
    std::vector<std::pair<int, int>> weak;

    for (int a = 1; a < argc; ++a) {
        const std::string arg = argv[a];
        auto value = [&]() -> std::string {
            if (a + 1 >= argc) {
                std::cerr << "missing value for " << arg << '\n';
                std::exit(2);
            }
            return argv[++a];
        };
        if (arg == "--c-rate") c_rate = std::stod(value());
        else if (arg == "--minutes") minutes = std::stod(value());
        else if (arg == "--h") h = std::stod(value());
        else if (arg == "--dt") dt = std::stod(value());
        else if (arg == "--dx-mm") dx_mm = std::stod(value());
        else if (arg == "--out") out = value();
        else if (arg == "--steady") steady = true;
        else if (arg == "--weak") {
            int r = 0, c = 0;
            if (std::sscanf(value().c_str(), "%d,%d", &r, &c) != 2) {
                std::cerr << "--weak expects ROW,COL\n";
                return 2;
            }
            weak.emplace_back(r, c);
        } else if (arg == "-h" || arg == "--help") {
            usage();
            return 0;
        } else {
            std::cerr << "unknown argument " << arg << '\n';
            usage();
            return 2;
        }
    }

    bpack::Params params;
    params.cooling.h_w_m2k = h;
    params.module.dx_m = dx_mm * 1e-3;
    bpack::Simulation sim(params);
    sim.set_c_rate(c_rate);
    for (auto [r, c] : weak) {
        if (r < 0 || r >= sim.grid().rows || c < 0 || c >= sim.grid().cols) {
            std::cerr << "--weak out of range\n";
            return 2;
        }
        sim.set_weak(r * sim.grid().cols + c, true);
    }

    std::vector<bpack::Snapshot> history{sim.snapshot()};
    const auto t0 = std::chrono::steady_clock::now();
    int steps = 0;
    if (steady) {
        steps = sim.solve_steady();
    } else {
        const int n_steps = static_cast<int>(std::lround(minutes * 60.0 / dt));
        for (; steps < n_steps; ++steps) {
            sim.step(dt);
            if (std::fmod(sim.time() + 1e-9, 10.0) < dt) history.push_back(sim.snapshot());
        }
    }
    const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    std::filesystem::create_directories(out);
    const bpack::Snapshot s = sim.snapshot();
    const double t_lo = params.cooling.t_plate_c;
    const double t_hi = std::max(s.t_max_c, t_lo + 1.0);
    const auto weak_cells = sim.weak_cells();
    bool ok = bpack::write_png(out + "/temperature.png",
                               bpack::render_heatmap(sim.grid(), sim.temperature(), t_lo, t_hi, 5, &weak_cells));
    ok = bpack::write_cells_csv(out + "/cells.csv", sim.grid(), sim.cells()) && ok;
    if (!steady) ok = bpack::write_history_csv(out + "/history.csv", history) && ok;
    if (!ok) {
        std::cerr << "could not write results to " << out << '\n';
        return 1;
    }

    std::printf("grid %d x %d = %d nodes, %d cells (%dS%dP)\n", sim.grid().nx, sim.grid().ny,
                sim.grid().n_nodes(), sim.grid().n_cells(), sim.grid().rows, sim.grid().cols);
    std::printf("%s: %d %s in %.3f s\n", steady ? "steady state" : "transient", steps,
                steady ? "iterations" : "steps", wall_s);
    std::printf("C-rate %.2f (%.1f A per group), h = %.0f W/m2K, time %.0f s\n", c_rate,
                sim.group_current(), h, s.time_s);
    std::printf("T max %.2f C | cells %.2f .. %.2f C (dT %.2f) | cell current %.2f .. %.2f A | heat %.1f W\n",
                s.t_max_c, s.cell_t_min_c, s.cell_t_max_c, s.cell_t_max_c - s.cell_t_min_c,
                s.cell_i_min_a, s.cell_i_max_a, s.heat_w);
    std::printf("map colour range %.1f .. %.1f C -> %s/temperature.png\n", t_lo, t_hi, out.c_str());
    return 0;
}
