#pragma once

#include <vector>

#include "core/params.hpp"

namespace bpack {

// Internal resistance of a cell at temperature t_c (Arrhenius law): falls as the cell warms up.
double cell_resistance(const CellParams& p, double t_c);

// Current of each cell. The module is `rows` groups in series; in each group `cols` cells are
// in parallel. Every group carries the same current `group_current_a`; inside a group it splits
// like in a current divider (Kirchhoff): I_k = I * (1/R_k) / sum_j(1/R_j).
// resistances and the result are indexed cell = row * cols + col.
std::vector<double> split_currents(const std::vector<double>& resistances, int rows, int cols,
                                   double group_current_a);

}  // namespace bpack
