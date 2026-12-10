#pragma once

#include <vector>

#include "core/params.hpp"

namespace bpack {

// Top view of the module as a uniform square grid. Each node is either inside a cell
// (cell index >= 0) or in the potting between the cells (-1).
// Node (i, j): i = column (x, to the right), j = row (y, downwards); spacing dx.
struct Grid {
    int nx = 0;
    int ny = 0;
    double dx = 0.0;
    int rows = 0;
    int cols = 0;
    double pitch = 0.0;
    double margin = 0.0;
    double cell_radius = 0.0;
    std::vector<int> cell_of_node;               // size nx*ny
    std::vector<std::vector<int>> nodes_of_cell;  // size rows*cols

    int node(int i, int j) const { return j * nx + i; }
    int n_nodes() const { return nx * ny; }
    int n_cells() const { return rows * cols; }
    double cell_cx(int cell) const { return margin + (cell % cols + 0.5) * pitch; }
    double cell_cy(int cell) const { return margin + (cell / cols + 0.5) * pitch; }
    // Index of the cell containing point (x, y) in metres, or -1.
    int cell_at(double x, double y) const;
};

Grid build_grid(const Params& p);

}  // namespace bpack
