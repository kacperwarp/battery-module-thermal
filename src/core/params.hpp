#pragma once

namespace bpack {

// All values are approximate, typical for a cylindrical 21700 Li-ion cell and a potted
// module. They give a plausible demo, not a model of a specific product.
struct CellParams {
    double diameter_m = 0.021;
    double length_m = 0.070;        // also the thickness of the 2D slab (module height)
    double capacity_ah = 5.0;       // 1C = 5 A per cell
    double r_ref_ohm = 0.020;       // internal resistance at t_ref_c
    double t_ref_c = 25.0;
    double arrhenius_b_k = 2400.0;  // Ea / R_gas (Ea ~ 20 kJ/mol): R drops ~40% from 25 to 45 C
    double k_w_mk = 0.8;            // radial thermal conductivity of the wound electrode stack
    double rho_cp_j_m3k = 2.9e6;    // 70 g * 1000 J/(kg K) / 24.2 cm^3
};

struct ModuleParams {
    int rows = 4;                   // series groups; one row = one parallel group
    int cols = 6;                   // cells connected in parallel in each group
    double pitch_m = 0.024;         // centre-to-centre spacing of the cells
    double margin_m = 0.004;        // potting between the outer cells and the module wall
    double dx_m = 0.001;            // grid spacing
    double filler_k_w_mk = 0.6;     // thermally conductive potting compound
    double filler_rho_cp_j_m3k = 1.8e6;
    double weak_factor = 1.5;       // resistance multiplier of a "weak" (aged) cell
};

struct CoolingParams {
    double h_w_m2k = 500.0;         // effective heat transfer coefficient to the cold plate
    double t_plate_c = 25.0;        // cold plate temperature
};

struct Params {
    CellParams cell;
    ModuleParams module;
    CoolingParams cooling;
    double initial_t_c = 25.0;
};

}  // namespace bpack
