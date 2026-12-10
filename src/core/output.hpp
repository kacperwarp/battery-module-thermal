#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "core/geometry.hpp"
#include "core/simulation.hpp"

namespace bpack {

struct Rgb {
    std::uint8_t r = 0, g = 0, b = 0;
};

struct Image {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgb;  // row-major, 3 bytes per pixel

    Image() = default;
    Image(int w, int h) : width(w), height(h), rgb(static_cast<size_t>(3) * w * h, 0) {}
    void set(int x, int y, Rgb c) {
        const size_t i = 3 * (static_cast<size_t>(y) * width + x);
        rgb[i] = c.r;
        rgb[i + 1] = c.g;
        rgb[i + 2] = c.b;
    }
};

// Colour scale for v in [0, 1] (dark purple -> red -> yellow, similar to "inferno").
Rgb colormap(double v);

// Temperature map: each grid node becomes scale x scale pixels; temperatures outside
// [t_lo, t_hi] are clipped. Cell outlines (optional) are drawn in grey, weak cells in cyan.
Image render_heatmap(const Grid& grid, const Eigen::VectorXd& t, double t_lo, double t_hi,
                     int scale, const std::vector<bool>* weak = nullptr, bool outlines = true);

// Minimal PNG writer (8-bit RGB, uncompressed deflate blocks). Returns false on I/O error.
bool write_png(const std::string& path, const Image& img);

bool write_cells_csv(const std::string& path, const Grid& grid, const std::vector<CellState>& cells);
bool write_history_csv(const std::string& path, const std::vector<Snapshot>& history);

}  // namespace bpack
