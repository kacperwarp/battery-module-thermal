#include "core/output.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>

namespace bpack {

Rgb colormap(double v) {
    static constexpr std::array<std::array<double, 3>, 8> stops = {{
        {0, 0, 4}, {40, 11, 84}, {101, 21, 110}, {159, 42, 99},
        {212, 72, 66}, {245, 125, 21}, {250, 193, 39}, {252, 255, 164},
    }};
    if (!std::isfinite(v)) v = 0.0;
    v = std::clamp(v, 0.0, 1.0) * (stops.size() - 1);
    const size_t i = std::min(static_cast<size_t>(v), stops.size() - 2);
    const double f = v - static_cast<double>(i);
    auto mix = [&](int ch) {
        return static_cast<std::uint8_t>(std::lround(stops[i][ch] + f * (stops[i + 1][ch] - stops[i][ch])));
    };
    return {mix(0), mix(1), mix(2)};
}

Image render_heatmap(const Grid& grid, const Eigen::VectorXd& t, double t_lo, double t_hi,
                     int scale, const std::vector<bool>* weak, bool outlines) {
    Image img(grid.nx * scale, grid.ny * scale);
    const double span = t_hi > t_lo ? t_hi - t_lo : 1.0;
    const double px = grid.dx / scale;  // pixel size in metres
    for (int y = 0; y < img.height; ++y) {
        for (int x = 0; x < img.width; ++x) {
            const int n = grid.node(x / scale, y / scale);
            Rgb c = colormap((t[n] - t_lo) / span);
            if (!outlines) {
                img.set(x, y, c);
                continue;
            }
            // Outline: pixels close to the circle of the nearest cell.
            const double xm = (x + 0.5) * px, ym = (y + 0.5) * px;
            const int col = std::clamp(static_cast<int>((xm - grid.margin) / grid.pitch), 0, grid.cols - 1);
            const int row = std::clamp(static_cast<int>((ym - grid.margin) / grid.pitch), 0, grid.rows - 1);
            const int cell = row * grid.cols + col;
            const double d = std::hypot(xm - grid.cell_cx(cell), ym - grid.cell_cy(cell));
            const bool is_weak = weak && (*weak)[cell];
            const double width = (is_weak ? 2.5 : 1.0) * std::max(px, grid.dx * 0.25);
            if (std::abs(d - grid.cell_radius) < width)
                c = is_weak ? Rgb{0, 220, 255} : Rgb{170, 170, 170};
            img.set(x, y, c);
        }
    }
    return img;
}

namespace {

std::uint32_t crc32(const std::uint8_t* data, size_t len, std::uint32_t crc = 0xFFFFFFFFu) {
    static const auto table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t n = 0; n < 256; ++n) {
            std::uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[n] = c;
        }
        return t;
    }();
    for (size_t i = 0; i < len; ++i) crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    return crc;
}

void put_u32_be(std::vector<std::uint8_t>& out, std::uint32_t v) {
    for (int s = 24; s >= 0; s -= 8) out.push_back(static_cast<std::uint8_t>(v >> s));
}

void write_chunk(std::ofstream& f, const char* type, const std::vector<std::uint8_t>& data) {
    std::vector<std::uint8_t> buf;
    put_u32_be(buf, static_cast<std::uint32_t>(data.size()));
    buf.insert(buf.end(), type, type + 4);
    buf.insert(buf.end(), data.begin(), data.end());
    const std::uint32_t crc = crc32(buf.data() + 4, buf.size() - 4) ^ 0xFFFFFFFFu;
    put_u32_be(buf, crc);
    f.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
}

}  // namespace

bool write_png(const std::string& path, const Image& img) {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    static const std::uint8_t signature[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    f.write(reinterpret_cast<const char*>(signature), 8);

    std::vector<std::uint8_t> ihdr;
    put_u32_be(ihdr, static_cast<std::uint32_t>(img.width));
    put_u32_be(ihdr, static_cast<std::uint32_t>(img.height));
    ihdr.insert(ihdr.end(), {8, 2, 0, 0, 0});  // 8 bit, RGB, deflate, no filter, no interlace
    write_chunk(f, "IHDR", ihdr);

    // Raw scanlines: filter byte 0 + RGB row.
    std::vector<std::uint8_t> raw;
    const size_t row_bytes = static_cast<size_t>(3) * img.width;
    raw.reserve((row_bytes + 1) * img.height);
    for (int y = 0; y < img.height; ++y) {
        raw.push_back(0);
        raw.insert(raw.end(), img.rgb.begin() + y * row_bytes, img.rgb.begin() + (y + 1) * row_bytes);
    }

    // zlib stream with "stored" (uncompressed) deflate blocks of at most 65535 bytes.
    std::vector<std::uint8_t> z = {0x78, 0x01};
    std::uint32_t a = 1, b = 0;  // Adler-32
    for (size_t pos = 0; pos < raw.size() || pos == 0;) {
        const size_t len = std::min<size_t>(65535, raw.size() - pos);
        const bool last = pos + len >= raw.size();
        z.push_back(last ? 1 : 0);
        z.push_back(static_cast<std::uint8_t>(len & 0xFF));
        z.push_back(static_cast<std::uint8_t>(len >> 8));
        z.push_back(static_cast<std::uint8_t>(~len & 0xFF));
        z.push_back(static_cast<std::uint8_t>((~len >> 8) & 0xFF));
        for (size_t i = pos; i < pos + len; ++i) {
            z.push_back(raw[i]);
            a = (a + raw[i]) % 65521;
            b = (b + a) % 65521;
        }
        pos += len;
        if (last) break;
    }
    put_u32_be(z, (b << 16) | a);
    write_chunk(f, "IDAT", z);
    write_chunk(f, "IEND", {});
    return static_cast<bool>(f);
}

bool write_cells_csv(const std::string& path, const Grid& grid, const std::vector<CellState>& cells) {
    std::ofstream f(path);
    if (!f) return false;
    f << "cell,row,col,weak,t_mean_c,resistance_mohm,current_a,heat_w\n";
    for (size_t c = 0; c < cells.size(); ++c) {
        const CellState& s = cells[c];
        f << c << ',' << c / grid.cols << ',' << c % grid.cols << ',' << (s.weak ? 1 : 0) << ','
          << s.t_mean_c << ',' << s.resistance_ohm * 1e3 << ',' << s.current_a << ',' << s.power_w << '\n';
    }
    return static_cast<bool>(f);
}

bool write_history_csv(const std::string& path, const std::vector<Snapshot>& history) {
    std::ofstream f(path);
    if (!f) return false;
    f << "time_s,t_max_c,cell_t_min_c,cell_t_max_c,cell_dt_c,cell_i_min_a,cell_i_max_a,heat_w\n";
    for (const Snapshot& s : history) {
        f << s.time_s << ',' << s.t_max_c << ',' << s.cell_t_min_c << ',' << s.cell_t_max_c << ','
          << s.cell_t_max_c - s.cell_t_min_c << ',' << s.cell_i_min_a << ',' << s.cell_i_max_a << ','
          << s.heat_w << '\n';
    }
    return static_cast<bool>(f);
}

}  // namespace bpack
