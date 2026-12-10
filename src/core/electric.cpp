#include "core/electric.hpp"

#include <cmath>
#include <stdexcept>

namespace bpack {

double cell_resistance(const CellParams& p, double t_c) {
    const double t_k = t_c + 273.15;
    const double t_ref_k = p.t_ref_c + 273.15;
    return p.r_ref_ohm * std::exp(p.arrhenius_b_k * (1.0 / t_k - 1.0 / t_ref_k));
}

std::vector<double> split_currents(const std::vector<double>& resistances, int rows, int cols,
                                   double group_current_a) {
    if (static_cast<int>(resistances.size()) != rows * cols)
        throw std::invalid_argument("split_currents: wrong number of resistances");
    std::vector<double> currents(resistances.size());
    for (int r = 0; r < rows; ++r) {
        double conductance_sum = 0.0;
        for (int c = 0; c < cols; ++c) {
            const double res = resistances[r * cols + c];
            if (!(res > 0.0)) throw std::invalid_argument("split_currents: resistance must be > 0");
            conductance_sum += 1.0 / res;
        }
        for (int c = 0; c < cols; ++c)
            currents[r * cols + c] = group_current_a / resistances[r * cols + c] / conductance_sum;
    }
    return currents;
}

}  // namespace bpack
