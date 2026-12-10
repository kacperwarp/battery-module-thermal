// Interactive window: live temperature map of the module while charging.
// Click a cell to make it "weak" (higher resistance). Sliders: C-rate, cooling, speed.
//
//   bpack_gui            interactive
//   bpack_gui --demo     run 15 min at 3C with one weak cell, save a screenshot, exit

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "raylib.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"

#include "core/output.hpp"
#include "core/simulation.hpp"

namespace {

constexpr int kWindowW = 1300;
constexpr int kWindowH = 800;
constexpr int kScale = 5;              // screen pixels per grid node (1 mm)
constexpr float kMapX = 20, kMapY = 50;
constexpr double kStepS = 1.0;         // simulation time step
constexpr double kSampleS = 5.0;       // history sampling interval

Color to_color(bpack::Rgb c) { return Color{c.r, c.g, c.b, 255}; }

void draw_legend(float x, float y, float h, double lo, double hi) {
    for (int k = 0; k < static_cast<int>(h); ++k) {
        const double v = 1.0 - k / h;
        DrawRectangle(static_cast<int>(x), static_cast<int>(y) + k, 22, 1, to_color(bpack::colormap(v)));
    }
    DrawRectangleLines(static_cast<int>(x), static_cast<int>(y), 22, static_cast<int>(h), GRAY);
    for (int k = 0; k <= 5; ++k) {
        const double v = hi - (hi - lo) * k / 5.0;
        DrawText(TextFormat("%.0f C", v), static_cast<int>(x) + 28, static_cast<int>(y + h * k / 5.0) - 8, 16, DARKGRAY);
    }
}

void draw_chart(Rectangle r, const std::vector<bpack::Snapshot>& hist) {
    DrawRectangleRec(r, Color{248, 248, 248, 255});
    DrawRectangleLinesEx(r, 1, LIGHTGRAY);
    double t_end = 900.0, y_max = 40.0;
    for (const auto& s : hist) {
        t_end = std::max(t_end, s.time_s);
        y_max = std::max(y_max, s.t_max_c + 5.0);
    }
    y_max = std::ceil(y_max / 10.0) * 10.0;
    auto px = [&](double t) { return r.x + static_cast<float>(t / t_end) * r.width; };
    auto py = [&](double v) { return r.y + r.height - static_cast<float>(v / y_max) * r.height; };
    for (double v = 0; v <= y_max + 1e-9; v += 10) {
        DrawLineV({r.x, py(v)}, {r.x + r.width, py(v)}, Color{225, 225, 225, 255});
        DrawText(TextFormat("%.0f", v), static_cast<int>(r.x) - 26, static_cast<int>(py(v)) - 6, 14, GRAY);
    }
    for (int k = 0; k <= 5; ++k) {
        const double t = t_end * k / 5.0;
        DrawText(TextFormat("%.0f min", t / 60.0), static_cast<int>(px(t)) - 18, static_cast<int>(r.y + r.height) + 4, 14, GRAY);
    }
    for (size_t i = 1; i < hist.size(); ++i) {
        const auto& a = hist[i - 1];
        const auto& b = hist[i];
        DrawLineEx({px(a.time_s), py(a.t_max_c)}, {px(b.time_s), py(b.t_max_c)}, 2, RED);
        DrawLineEx({px(a.time_s), py(a.cell_t_max_c - a.cell_t_min_c)},
                   {px(b.time_s), py(b.cell_t_max_c - b.cell_t_min_c)}, 2, BLUE);
    }
    DrawText("T max [C]", static_cast<int>(r.x) + 8, static_cast<int>(r.y) + 6, 16, RED);
    DrawText("cell dT (max - min) [C]", static_cast<int>(r.x) + 100, static_cast<int>(r.y) + 6, 16, BLUE);
}

std::string save_results(const bpack::Simulation& sim, const std::vector<bpack::Snapshot>& hist,
                         double t_lo, double t_hi) {
    namespace fs = std::filesystem;
    fs::create_directories("results");
    const std::string base = TextFormat("results/gui_%.1fC_t%04.0fs", sim.c_rate(), sim.time());
    const auto weak = sim.weak_cells();
    const bool ok =
        bpack::write_png(base + "_map.png", bpack::render_heatmap(sim.grid(), sim.temperature(), t_lo, t_hi, kScale, &weak)) &&
        bpack::write_cells_csv(base + "_cells.csv", sim.grid(), sim.cells()) &&
        bpack::write_history_csv(base + "_history.csv", hist);
    return ok ? "Saved " + base + "_*" : "Could not save to results/";
}

}  // namespace

int main(int argc, char** argv) {
    const bool demo = argc > 1 && std::strcmp(argv[1], "--demo") == 0;

    bpack::Simulation sim;
    const bpack::Grid& grid = sim.grid();
    const double t_plate = sim.params().cooling.t_plate_c;

    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(kWindowW, kWindowH, "Battery module - electro-thermal simulation");
    SetTargetFPS(60);
    GuiSetStyle(DEFAULT, TEXT_SIZE, 16);

    bpack::Image frame = bpack::render_heatmap(grid, sim.temperature(), t_plate, t_plate + 1, 1, nullptr, false);
    Image rl_img{frame.rgb.data(), frame.width, frame.height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8};
    Texture2D tex = LoadTextureFromImage(rl_img);
    SetTextureFilter(tex, TEXTURE_FILTER_BILINEAR);

    float c_rate = 2.0f, h = 500.0f, speed = 60.0f;
    float applied_h = h;
    bool running = demo, auto_range = true;
    double accum = 0.0, next_sample = 0.0;
    std::vector<bpack::Snapshot> history;
    std::string status = "Click a cell to make it weak (+50% resistance).";

    if (demo) {
        c_rate = 3.0f;
        sim.set_weak(1 * grid.cols + 2, true);
    }

    const float map_w = static_cast<float>(grid.nx * kScale);
    const float map_h = static_cast<float>(grid.ny * kScale);
    const float panel_x = kMapX + map_w + 160;

    while (!WindowShouldClose()) {
        // ---- simulation ----
        sim.set_c_rate(c_rate);
        if (h != applied_h) {
            sim.set_cooling(h);  // new matrix -> refactorized on the next step
            applied_h = h;
        }
        if (running) {
            accum += (demo ? 1.0 / 60.0 : std::min(GetFrameTime(), 0.1f)) * (demo ? 900.0 : speed);
            int budget = 400;  // max steps per frame
            while (accum >= kStepS && budget-- > 0) {
                if (sim.time() >= next_sample) {
                    history.push_back(sim.snapshot());
                    next_sample += kSampleS;
                }
                sim.step(kStepS);
                accum -= kStepS;
            }
        }
        const bpack::Snapshot snap = sim.snapshot();

        // ---- input: hover / click on a cell ----
        const Vector2 m = GetMousePosition();
        int hover = -1;
        if (m.x >= kMapX && m.x < kMapX + map_w && m.y >= kMapY && m.y < kMapY + map_h)
            hover = grid.cell_at((m.x - kMapX) / kScale * grid.dx, (m.y - kMapY) / kScale * grid.dx);
        if (hover >= 0 && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) sim.toggle_weak(hover);

        // ---- render map into the texture ----
        const double t_lo = t_plate;
        const double t_hi = auto_range ? std::max(snap.t_max_c, t_lo + 2.0) : 65.0;
        frame = bpack::render_heatmap(grid, sim.temperature(), t_lo, t_hi, 1, nullptr, false);
        UpdateTexture(tex, frame.rgb.data());

        BeginDrawing();
        ClearBackground(RAYWHITE);
        DrawText("Battery module 4S6P (24 x 21700) - top view, cold plate underneath", 20, 14, 20, DARKGRAY);
        DrawTexturePro(tex, {0, 0, static_cast<float>(grid.nx), static_cast<float>(grid.ny)},
                       {kMapX, kMapY, map_w, map_h}, {0, 0}, 0, WHITE);
        for (int c = 0; c < grid.n_cells(); ++c) {
            const Vector2 ctr{kMapX + static_cast<float>(grid.cell_cx(c) / grid.dx) * kScale,
                              kMapY + static_cast<float>(grid.cell_cy(c) / grid.dx) * kScale};
            const float rad = static_cast<float>(grid.cell_radius / grid.dx) * kScale;
            if (sim.is_weak(c)) DrawRing(ctr, rad - 3, rad + 1, 0, 360, 48, SKYBLUE);
            else DrawCircleLinesV(ctr, rad, c == hover ? WHITE : Fade(LIGHTGRAY, 0.7f));
        }
        for (int r = 0; r < grid.rows; ++r)
            DrawText(TextFormat("group %d", r + 1), static_cast<int>(kMapX + map_w) + 4,
                     static_cast<int>(kMapY + (grid.margin + (r + 0.5) * grid.pitch) / grid.dx * kScale) - 8, 14, GRAY);
        draw_legend(kMapX + map_w + 64, kMapY, map_h, t_lo, t_hi);

        // ---- control panel ----
        float y = kMapY;
        const float w = kWindowW - panel_x - 90;
        DrawText("Charging current", static_cast<int>(panel_x), static_cast<int>(y), 18, DARKGRAY);
        GuiSliderBar({panel_x, y + 24, w, 20}, nullptr, TextFormat("%.1f C", c_rate), &c_rate, 0.0f, 4.0f);
        y += 64;
        DrawText("Cooling h [W/m2K]", static_cast<int>(panel_x), static_cast<int>(y), 18, DARKGRAY);
        GuiSliderBar({panel_x, y + 24, w, 20}, nullptr, TextFormat("%.0f", h), &h, 50.0f, 2000.0f);
        y += 64;
        DrawText("Speed (simulated s per real s)", static_cast<int>(panel_x), static_cast<int>(y), 18, DARKGRAY);
        GuiSliderBar({panel_x, y + 24, w, 20}, nullptr, TextFormat("x%.0f", speed), &speed, 1.0f, 300.0f);
        y += 70;
        const float bw = (kWindowW - panel_x - 40) / 2 - 5;
        if (GuiButton({panel_x, y, bw, 32}, running ? "Pause" : "Start")) running = !running;
        if (GuiButton({panel_x + bw + 10, y, bw, 32}, "Reset")) {
            sim.reset();
            history.clear();
            accum = next_sample = 0.0;
        }
        y += 42;
        if (GuiButton({panel_x, y, bw, 32}, "Clear weak cells"))
            for (int c = 0; c < grid.n_cells(); ++c) sim.set_weak(c, false);
        if (GuiButton({panel_x + bw + 10, y, bw, 32}, "Save PNG + CSV"))
            status = save_results(sim, history, t_lo, t_hi);
        y += 44;
        GuiCheckBox({panel_x, y, 20, 20}, "Auto colour range", &auto_range);
        y += 40;

        const int sec = static_cast<int>(snap.time_s);
        DrawText(TextFormat("Time         %02d:%02d", sec / 60, sec % 60), static_cast<int>(panel_x), static_cast<int>(y), 20, BLACK);
        DrawText(TextFormat("Group current %.1f A", sim.group_current()), static_cast<int>(panel_x), static_cast<int>(y + 26), 20, BLACK);
        DrawText(TextFormat("T max        %.1f C", snap.t_max_c), static_cast<int>(panel_x), static_cast<int>(y + 52), 20, RED);
        DrawText(TextFormat("Cells        %.1f .. %.1f C", snap.cell_t_min_c, snap.cell_t_max_c), static_cast<int>(panel_x), static_cast<int>(y + 78), 20, BLACK);
        DrawText(TextFormat("Cell current %.1f .. %.1f A", snap.cell_i_min_a, snap.cell_i_max_a), static_cast<int>(panel_x), static_cast<int>(y + 104), 20, BLACK);
        DrawText(TextFormat("Total heat   %.1f W", snap.heat_w), static_cast<int>(panel_x), static_cast<int>(y + 130), 20, BLACK);

        if (hover >= 0) {
            const auto& c = sim.cells()[hover];
            DrawText(TextFormat("Cell row %d, col %d%s", hover / grid.cols + 1, hover % grid.cols + 1, c.weak ? " (weak)" : ""),
                     static_cast<int>(panel_x), static_cast<int>(y + 170), 18, DARKBLUE);
            DrawText(TextFormat("T %.1f C | I %.2f A | R %.1f mOhm | %.2f W", c.t_mean_c, c.current_a,
                                c.resistance_ohm * 1e3, c.power_w),
                     static_cast<int>(panel_x), static_cast<int>(y + 194), 18, DARKBLUE);
        }
        DrawText(status.c_str(), 20, kWindowH - 26, 16, GRAY);

        draw_chart({kMapX + 30, kMapY + map_h + 30, map_w - 30, kWindowH - (kMapY + map_h + 30) - 50}, history);
        EndDrawing();

        if (demo && sim.time() >= 900.0) {
            TakeScreenshot("gui_demo.png");
            break;
        }
    }

    UnloadTexture(tex);
    CloseWindow();
    return 0;
}
