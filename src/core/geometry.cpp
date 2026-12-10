#include "core/geometry.hpp"

#include <cmath>
#include <stdexcept>

namespace bpack {

int Grid::cell_at(double x, double y) const {
    const int col = static_cast<int>(std::floor((x - margin) / pitch));
    const int row = static_cast<int>(std::floor((y - margin) / pitch));
    if (col < 0 || col >= cols || row < 0 || row >= rows) return -1;
    const int cell = row * cols + col;
    const double ddx = x - cell_cx(cell);
    const double ddy = y - cell_cy(cell);
    return ddx * ddx + ddy * ddy <= cell_radius * cell_radius ? cell : -1;
}

Grid build_grid(const Params& p) {
    const ModuleParams& m = p.module;
    if (m.rows < 1 || m.cols < 1 || m.dx_m <= 0.0 || m.pitch_m < p.cell.diameter_m)
        throw std::invalid_argument("build_grid: invalid module parameters");

    Grid g;
    g.rows = m.rows;
    g.cols = m.cols;
    g.dx = m.dx_m;
    g.pitch = m.pitch_m;
    g.margin = m.margin_m;
    g.cell_radius = 0.5 * p.cell.diameter_m;
    g.nx = static_cast<int>(std::lround((m.cols * m.pitch_m + 2.0 * m.margin_m) / m.dx_m));
    g.ny = static_cast<int>(std::lround((m.rows * m.pitch_m + 2.0 * m.margin_m) / m.dx_m));

    g.cell_of_node.assign(g.n_nodes(), -1);
    g.nodes_of_cell.assign(g.n_cells(), {});
    for (int j = 0; j < g.ny; ++j) {
        for (int i = 0; i < g.nx; ++i) {
            // A node belongs to a cell if the node centre lies inside the circle.
            const int cell = g.cell_at((i + 0.5) * g.dx, (j + 0.5) * g.dx);
            const int n = g.node(i, j);
            g.cell_of_node[n] = cell;
            if (cell >= 0) g.nodes_of_cell[cell].push_back(n);
        }
    }
    for (const auto& nodes : g.nodes_of_cell)
        if (nodes.empty()) throw std::invalid_argument("build_grid: grid too coarse for the cells");
    return g;
}

}  // namespace bpack
