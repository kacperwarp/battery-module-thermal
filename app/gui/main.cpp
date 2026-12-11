// Interactive window: live temperature map of the battery module while charging.
//
//   bpack_gui            interactive
//   bpack_gui --demo     3C with one weak cell for 15 min, saves gui_demo.png and exits
//
// Keys: Space play/pause, Right arrow +1 min, R reset, F fullscreen. Click a cell to make it weak.
// The window can be resized; the layout is drawn at a fixed logical size and scaled to fit.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <exception>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "raylib.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"

#include "core/output.hpp"
#include "core/simulation.hpp"

namespace {

// ------------------------------------------------------------------ layout and theme

constexpr int kW = 1400;  // logical layout size
constexpr int kH = 860;
constexpr int kScale = 5;            // logical pixels per grid node (1 mm)
constexpr float kMapX = 36, kMapY = 104;
constexpr double kStepS = 1.0;       // simulation time step
constexpr double kFrameS = 10.0;     // a full frame is recorded every 10 s of simulated time
constexpr double kLimitC = 45.0;     // typical upper temperature limit for charging a Li-ion cell
constexpr double kSpeeds[] = {1.0, 10.0, 50.0, 100.0};

// Defaults of the scenario ("Set defaults")
constexpr float kDefaultCRate = 2.0f;
constexpr float kDefaultH = 500.0f;
constexpr float kDefaultDurationMin = 15.0f;

const Color kBg{13, 15, 20, 255};
const Color kCard{23, 26, 33, 255};
const Color kBorder{40, 45, 56, 255};
const Color kText{230, 233, 240, 255};
const Color kMuted{138, 146, 162, 255};
const Color kGridLine{40, 45, 56, 255};
const Color kAccent{88, 190, 255, 255};
const Color kHot{255, 122, 69, 255};
const Color kCool{110, 168, 255, 255};
const Color kWarn{255, 84, 84, 255};
const Color kWeak{0, 225, 255, 255};

Font g_regular, g_bold;

void text(const char* s, float x, float y, float size, Color c, bool bold = false) {
    DrawTextEx(bold ? g_bold : g_regular, s, {x, y}, size, 0, c);
}
float text_width(const char* s, float size, bool bold = false) {
    return MeasureTextEx(bold ? g_bold : g_regular, s, size, 0).x;
}
void text_right(const char* s, float right, float y, float size, Color c, bool bold = false) {
    text(s, right - text_width(s, size, bold), y, size, c, bold);
}

void card(Rectangle r, const char* title) {
    const float roundness = 20.0f / std::min(r.width, r.height);
    DrawRectangleRounded(r, roundness, 8, kCard);
    DrawRectangleRoundedLinesEx(r, roundness, 8, 1.0f, kBorder);
    if (title) text(title, r.x + 16, r.y + 12, 15, kMuted, true);
}

void dashed_hline(float x0, float x1, float y, Color c) {
    for (float x = x0; x < x1; x += 10) DrawLineEx({x, y}, {std::min(x + 6, x1), y}, 1.5f, c);
}
void dashed_vline(float x, float y0, float y1, Color c) {
    for (float y = y0; y < y1; y += 10) DrawLineEx({x, y}, {x, std::min(y + 6, y1)}, 1.5f, c);
}

Font load_font(const char* path, int size) {
    if (!FileExists(path)) return GetFontDefault();
    std::vector<int> cps;
    for (int c = 32; c < 127; ++c) cps.push_back(c);
    for (int c : {0xB0, 0xB7, 0xD7, 0x2013, 0x2192, 0x221E, 0x394, 0x3A9, 0x2026, 0xB2}) cps.push_back(c);
    Font f = LoadFontEx(path, size, cps.data(), static_cast<int>(cps.size()));
    GenTextureMipmaps(&f.texture);
    SetTextureFilter(f.texture, TEXTURE_FILTER_TRILINEAR);
    return f;
}

void apply_gui_style() {
    GuiSetFont(g_regular);
    GuiSetStyle(DEFAULT, TEXT_SIZE, 16);
    GuiSetStyle(DEFAULT, TEXT_SPACING, 0);
    GuiSetStyle(DEFAULT, BORDER_WIDTH, 1);
    auto set = [](int prop, Color c) { GuiSetStyle(DEFAULT, prop, ColorToInt(c)); };
    set(BORDER_COLOR_NORMAL, {60, 67, 82, 255});
    set(BASE_COLOR_NORMAL, {34, 38, 48, 255});
    set(TEXT_COLOR_NORMAL, kText);
    set(BORDER_COLOR_FOCUSED, kAccent);
    set(BASE_COLOR_FOCUSED, {44, 50, 63, 255});
    set(TEXT_COLOR_FOCUSED, WHITE);
    set(BORDER_COLOR_PRESSED, kAccent);
    set(BASE_COLOR_PRESSED, {38, 104, 148, 255});
    set(TEXT_COLOR_PRESSED, WHITE);
    set(BORDER_COLOR_DISABLED, {38, 42, 52, 255});
    set(BASE_COLOR_DISABLED, {27, 30, 38, 255});
    set(TEXT_COLOR_DISABLED, {88, 94, 108, 255});
    set(BACKGROUND_COLOR, kCard);
    set(LINE_COLOR, kGridLine);
    GuiSetStyle(SLIDER, BASE_COLOR_PRESSED, ColorToInt(kAccent));
    GuiSetStyle(TOGGLE, GROUP_PADDING, 4);
}

std::string mmss(double seconds) {
    const int s = static_cast<int>(std::lround(std::max(0.0, seconds)));
    return TextFormat("%02d:%02d", s / 60, s % 60);
}

// Rough, typical effective heat transfer coefficients of module cooling solutions.
const char* cooling_kind(double h) {
    if (h < 100) return "natural air";
    if (h < 300) return "forced air";
    if (h < 1000) return "liquid cold plate";
    return "intensive liquid";
}

// ------------------------------------------------------------------ application state

struct Frame {
    double time = 0.0;
    std::vector<float> t;
    std::vector<bpack::CellState> cells;
    bpack::Snapshot snap;
};

enum class Mode { Live, Replay, Steady };

struct App {
    std::unique_ptr<bpack::Simulation> sim;
    std::unique_ptr<bpack::Simulation> steady;  // steady-state preview, does not touch `sim`
    std::vector<Frame> frames;                  // recorded history of the live simulation
    double next_frame = 0.0;
    double accum = 0.0;
    bool running = false;
    bool past_end = false;   // the user chose to continue after the charge duration
    double view_t = -1.0;    // < 0: live; otherwise the moment of the history being shown
    bool branch = false;     // settings were changed while looking at the past
    bool dragging = false;

    float c_rate = kDefaultCRate;
    float h = kDefaultH;
    float duration_min = kDefaultDurationMin;
    int speed_idx = 2;
    int overlay = 0;  // 0 temperature labels, 1 current labels, 2 none
    bool find_pending = false;

    std::string message;
    double message_until = 0.0;

    void say(const std::string& m) {
        message = m;
        message_until = GetTime() + 6.0;
    }
    double duration_s() const { return duration_min * 60.0; }
    double last_time() const { return frames.back().time; }
    bool in_past() const { return view_t >= 0.0; }
    int view_index() const {
        const int i = static_cast<int>(std::lround(view_t / kFrameS));
        return std::clamp(i, 0, static_cast<int>(frames.size()) - 1);
    }
};

void record(App& a) {
    Frame f;
    f.time = a.sim->time();
    const Eigen::VectorXd& t = a.sim->temperature();
    f.t.assign(t.data(), t.data() + t.size());
    f.cells = a.sim->cells();
    f.snap = a.sim->snapshot();
    a.next_frame = f.time + kFrameS;
    a.frames.push_back(std::move(f));
}

void reset(App& a) {
    a.sim->reset();
    a.frames.clear();
    a.accum = 0.0;
    a.view_t = -1.0;
    a.branch = false;
    a.running = false;
    a.past_end = false;
    a.steady.reset();
    record(a);
}

void go_live(App& a) {
    a.view_t = -1.0;
    a.branch = false;
}

// Seek in the history (click on the timeline or the chart).
void seek(App& a, double t) {
    a.steady.reset();
    a.running = false;
    if (t >= a.last_time() - 1e-9) go_live(a);
    else a.view_t = std::max(0.0, t);
}

// When the settings were changed while looking at the past, the simulation restarts from that
// moment with the new settings and the later history is replaced ("what if").
void start_branch(App& a) {
    const Frame& f = a.frames[a.view_index()];
    Eigen::VectorXd t(static_cast<Eigen::Index>(f.t.size()));
    for (size_t k = 0; k < f.t.size(); ++k) t[static_cast<Eigen::Index>(k)] = f.t[k];
    a.sim->restore(t, f.time);
    a.frames.resize(a.view_index() + 1);
    a.next_frame = f.time + kFrameS;
    a.accum = 0.0;
    a.past_end = false;
    a.say("Continuing from " + mmss(f.time) + " with the new settings (later history replaced).");
    go_live(a);
}

void settings_changed_in_past(App& a) {
    if (!a.in_past() || a.branch) return;
    a.branch = true;
    a.running = false;
    a.say("Settings changed at " + mmss(a.frames[a.view_index()].time) +
          ": press Play to continue from here, or Live to return.");
}

void advance(App& a, double seconds) {
    const int n = static_cast<int>(std::lround(seconds / kStepS));
    for (int k = 0; k < n; ++k) {
        a.sim->step(kStepS);
        if (a.sim->time() + 1e-9 >= a.next_frame) record(a);
    }
}

std::unique_ptr<bpack::Simulation> like(const App& a, double c_rate) {
    bpack::Params p = a.sim->params();
    p.cooling.h_w_m2k = a.h;
    auto s = std::make_unique<bpack::Simulation>(p);
    s->set_c_rate(c_rate);
    for (int c = 0; c < s->grid().n_cells(); ++c)
        if (a.sim->is_weak(c)) s->set_weak(c, true);
    return s;
}

void compute_steady(App& a) {
    try {
        a.steady = like(a, a.c_rate);
        a.steady->solve_steady();
    } catch (const std::exception& e) {
        a.steady.reset();
        a.say(std::string("Steady state failed: ") + e.what());
    }
}

// Largest C-rate whose hottest point stays below the limit for the whole charge duration
// (current cooling and weak cells). Bisection over full transient runs with 10 s steps.
double find_max_c_rate(const App& a) {
    auto peak = [&](double c) {
        auto s = like(a, c);
        double t_max = s->snapshot().t_max_c;
        for (double t = 0.0; t < a.duration_s() - 1e-9; t += 10.0) {
            s->step(10.0);
            t_max = std::max(t_max, s->snapshot().t_max_c);
        }
        return t_max;
    };
    double lo = 0.0, hi = 8.0;
    if (peak(hi) <= kLimitC) return hi;
    for (int it = 0; it < 12; ++it) {
        const double mid = 0.5 * (lo + hi);
        (peak(mid) <= kLimitC ? lo : hi) = mid;
    }
    return lo;
}

std::string save_results(const App& a, double t_lo, double t_hi) {
    namespace fs = std::filesystem;
    fs::create_directories("results");
    const bpack::Simulation& s = *a.sim;
    const std::string base = TextFormat("results/gui_%.1fC_t%04.0fs", s.c_rate(), s.time());
    const auto weak = s.weak_cells();
    std::vector<bpack::Snapshot> hist;
    for (const Frame& f : a.frames) hist.push_back(f.snap);
    const bool ok =
        bpack::write_png(base + "_map.png", bpack::render_heatmap(s.grid(), s.temperature(), t_lo, t_hi, kScale, &weak)) &&
        bpack::write_cells_csv(base + "_cells.csv", s.grid(), s.cells()) &&
        bpack::write_history_csv(base + "_history.csv", hist);
    return ok ? "Saved " + base + "_map.png / _cells.csv / _history.csv" : "Could not write to results/";
}

// ------------------------------------------------------------------ charts

// Plot area and time range of the temperature chart (shared by drawing and click-to-seek).
Rectangle chart_plot(Rectangle r) { return {r.x + 52, r.y + 44, r.width - 72, r.height - 80}; }
double chart_t_end(const App& a) { return std::max(a.duration_s(), a.last_time()); }

void draw_temperature_chart(Rectangle r, const App& a, double cursor_t) {
    card(r, "TEMPERATURE OVER TIME");
    float lx = r.x + r.width - 16;
    auto legend = [&](const char* label, Color c, bool band) {
        lx -= text_width(label, 14);
        text(label, lx, r.y + 13, 14, kMuted);
        lx -= 22;
        if (band) DrawRectangleRec({lx, r.y + 15, 16, 12}, Fade(kHot, 0.3f));
        else DrawRectangleRec({lx, r.y + 20, 16, 3}, c);
        lx -= 18;
    };
    legend("45° limit", kWarn, false);
    legend("coolest cell", kCool, false);
    legend("spread between cells", kHot, true);
    legend("hottest spot", kHot, false);

    const Rectangle p = chart_plot(r);
    const double t_end = chart_t_end(a);
    double y_hi = 50.0;
    for (const Frame& f : a.frames) y_hi = std::max(y_hi, std::ceil((f.snap.t_max_c + 3.0) / 10.0) * 10.0);
    const double y_lo = 20.0;
    auto px = [&](double t) { return p.x + static_cast<float>(t / t_end) * p.width; };
    auto py = [&](double v) { return p.y + p.height - static_cast<float>((v - y_lo) / (y_hi - y_lo)) * p.height; };

    for (double v = y_lo; v <= y_hi + 1e-9; v += 10.0) {
        DrawLineEx({p.x, py(v)}, {p.x + p.width, py(v)}, 1, kGridLine);
        text_right(TextFormat("%.0f°", v), p.x - 8, py(v) - 8, 14, kMuted);
    }
    // tick step: the smallest "round" step with at most 8 ticks, preferably ending on the last minute
    const double minutes = t_end / 60.0;
    double tick = 60;
    for (double c : {1.0, 2.0, 3.0, 5.0, 10.0, 15.0, 30.0, 60.0})
        if (minutes / c <= 8 && std::fmod(minutes + 1e-9, c) < 1e-6) { tick = c; break; }
    if (tick == 60)
        for (double c : {1.0, 2.0, 5.0, 10.0, 15.0, 30.0, 60.0})
            if (minutes / c <= 8) { tick = c; break; }
    for (double m = 0; m <= minutes + 1e-9; m += tick) {
        const char* lbl = TextFormat("%.0f min", m);
        text(lbl, px(m * 60) - text_width(lbl, 14) / 2, p.y + p.height + 8, 14, kMuted);
    }

    const auto& fr = a.frames;
    for (size_t i = 1; i < fr.size(); ++i) {  // band between the coolest and the hottest cell
        const auto& s0 = fr[i - 1].snap;
        const auto& s1 = fr[i].snap;
        const Vector2 at{px(s0.time_s), py(s0.cell_t_max_c)}, ab{px(s0.time_s), py(s0.cell_t_min_c)};
        const Vector2 bt{px(s1.time_s), py(s1.cell_t_max_c)}, bb{px(s1.time_s), py(s1.cell_t_min_c)};
        DrawTriangle(at, ab, bb, Fade(kHot, 0.22f));
        DrawTriangle(at, bb, bt, Fade(kHot, 0.22f));
    }
    for (size_t i = 1; i < fr.size(); ++i) {
        const auto& s0 = fr[i - 1].snap;
        const auto& s1 = fr[i].snap;
        DrawLineEx({px(s0.time_s), py(s0.cell_t_min_c)}, {px(s1.time_s), py(s1.cell_t_min_c)}, 2, kCool);
        DrawLineEx({px(s0.time_s), py(s0.t_max_c)}, {px(s1.time_s), py(s1.t_max_c)}, 2.5f, kHot);
    }
    dashed_hline(p.x, p.x + p.width, py(kLimitC), kWarn);
    if (t_end > a.duration_s() + 1e-9) dashed_vline(px(a.duration_s()), p.y, p.y + p.height, kMuted);
    const float cx = px(cursor_t);
    DrawLineEx({cx, p.y}, {cx, p.y + p.height}, 1.5f, kAccent);
    DrawCircleV({cx, p.y}, 4, kAccent);
    if (CheckCollisionPointRec(GetMousePosition(), p)) {
        const float mx = GetMousePosition().x;
        DrawLineEx({mx, p.y}, {mx, p.y + p.height}, 1, Fade(kText, 0.25f));
    }
}

// Bars of the cell currents, grouped by parallel group. Returns the bar rectangles (for hover).
std::vector<Rectangle> current_bars(Rectangle p, int rows, int cols) {
    std::vector<Rectangle> bars(static_cast<size_t>(rows) * cols);
    const float group_gap = 16, bar_gap = 3;
    const float bar_w = (p.width - (rows - 1) * group_gap) / (rows * cols) - bar_gap;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            bars[r * cols + c] = {p.x + r * group_gap + (r * cols + c) * (bar_w + bar_gap), p.y, bar_w, p.height};
    return bars;
}

void draw_current_chart(Rectangle r, Rectangle p, const bpack::Grid& g, const std::vector<bpack::CellState>& cells,
                        double nominal_a, double t_lo, double t_hi, int hover) {
    card(r, "CELL CURRENTS");
    text_right("bar colour = cell temperature", r.x + r.width - 16, r.y + 13, 14, kMuted);
    double i_max = 0;
    for (const auto& c : cells) i_max = std::max(i_max, c.current_a);
    const double y_hi = std::max(5.0, std::ceil(std::max(nominal_a * 1.4, i_max * 1.1) / 5.0) * 5.0);
    auto py = [&](double v) { return p.y + p.height - static_cast<float>(v / y_hi) * p.height; };
    const double step = y_hi > 30 ? 10.0 : 5.0;
    for (double v = 0; v <= y_hi + 1e-9; v += step) {
        DrawLineEx({p.x, py(v)}, {p.x + p.width, py(v)}, 1, kGridLine);
        text_right(TextFormat("%.0f A", v), p.x - 6, py(v) - 8, 13, kMuted);
    }
    const auto bars = current_bars(p, g.rows, g.cols);
    for (size_t k = 0; k < cells.size(); ++k) {
        const auto& c = cells[k];
        const float top = py(c.current_a);
        const Rectangle b{bars[k].x, top, bars[k].width, p.y + p.height - top};
        const bpack::Rgb col = bpack::colormap((c.t_mean_c - t_lo) / (t_hi - t_lo));
        DrawRectangleRec(b, Color{col.r, col.g, col.b, 255});
        if (c.weak) DrawRectangleLinesEx(b, 2, kWeak);
        if (static_cast<int>(k) == hover) DrawRectangleLinesEx({b.x - 2, b.y - 2, b.width + 4, b.height + 4}, 1.5f, WHITE);
    }
    if (nominal_a > 0) {
        dashed_hline(p.x, p.x + p.width, py(nominal_a), kText);
        text(TextFormat("nominal %.1f A", nominal_a), p.x + 4, py(nominal_a) - 18, 13, kText);
    }
    for (int row = 0; row < g.rows; ++row) {
        const Rectangle& first = bars[row * g.cols];
        const Rectangle& last = bars[row * g.cols + g.cols - 1];
        const char* lbl = TextFormat("group %d", row + 1);
        text(lbl, (first.x + last.x + last.width) / 2 - text_width(lbl, 13) / 2, p.y + p.height + 6, 13, kMuted);
    }
}

// Timeline like a video player: recorded part, the shown moment (handle) and the live end.
void draw_timeline(Rectangle track, const App& a, double shown_t) {
    const double t_end = chart_t_end(a);
    auto px = [&](double t) { return track.x + static_cast<float>(t / t_end) * track.width; };
    const float cy = track.y + track.height / 2;
    DrawRectangleRounded({track.x, cy - 3, track.width, 6}, 1.0f, 6, Color{44, 49, 60, 255});
    DrawRectangleRounded({track.x, cy - 3, px(a.last_time()) - track.x, 6}, 1.0f, 6, Fade(kAccent, 0.35f));
    DrawRectangleRounded({track.x, cy - 3, px(shown_t) - track.x, 6}, 1.0f, 6, kAccent);
    DrawCircleV({px(a.last_time()), cy}, 4, a.in_past() ? kText : kAccent);  // live end
    DrawCircleV({px(shown_t), cy}, 8, WHITE);
    DrawCircleV({px(shown_t), cy}, 5, kAccent);
}

}  // namespace

// ------------------------------------------------------------------ main

int main(int argc, char** argv) {
    const bool demo = argc > 1 && std::strcmp(argv[1], "--demo") == 0;

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_HIGHDPI);
    InitWindow(kW, kH, "Battery module - electro-thermal simulation");
    if (!demo) {
        SetWindowState(FLAG_WINDOW_RESIZABLE);
        SetWindowMinSize(700, 430);  // fit the window on smaller screens (e.g. a laptop with the Dock visible)
        const int mon = GetCurrentMonitor();
        const float fit = std::min(1.0f, std::min(GetMonitorWidth(mon) * 0.94f / kW, GetMonitorHeight(mon) * 0.86f / kH));
        if (fit < 1.0f) {
            SetWindowSize(static_cast<int>(kW * fit), static_cast<int>(kH * fit));
            SetWindowPosition(static_cast<int>((GetMonitorWidth(mon) - kW * fit) / 2), 30);
        }
    }
    SetTargetFPS(60);
    g_regular = load_font(BPACK_FONT_REGULAR, 64);
    g_bold = load_font(BPACK_FONT_BOLD, 64);
    apply_gui_style();

    App a;
    a.sim = std::make_unique<bpack::Simulation>();
    a.sim->set_c_rate(a.c_rate);
    reset(a);
    const bpack::Grid& grid = a.sim->grid();
    const double t_plate = a.sim->params().cooling.t_plate_c;
    const float map_w = static_cast<float>(grid.nx * kScale);
    const float map_h = static_cast<float>(grid.ny * kScale);

    if (demo) {
        a.c_rate = 3.0f;
        a.sim->set_c_rate(a.c_rate);
        a.sim->set_weak(1 * grid.cols + 2, true);
        a.running = true;
    }

    bpack::Image frame_img = bpack::render_heatmap(grid, a.sim->temperature(), t_plate, t_plate + 1, 1, nullptr, false);
    Image rl_img{frame_img.rgb.data(), frame_img.width, frame_img.height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8};
    Texture2D tex = LoadTextureFromImage(rl_img);
    SetTextureFilter(tex, TEXTURE_FILTER_BILINEAR);

    const Rectangle map_card{20, 64, 860, 572};
    const Rectangle chart_card{20, 648, 860, 196};
    const Rectangle scen_card{896, 64, 484, 244};
    const Rectangle time_card{896, 320, 484, 150};
    const Rectangle info_card{896, 482, 484, 154};
    const Rectangle cur_card{896, 648, 484, 196};
    const Rectangle cur_plot{cur_card.x + 54, cur_card.y + 46, cur_card.width - 70, cur_card.height - 80};
    const auto bars = current_bars(cur_plot, grid.rows, grid.cols);
    const float x0 = scen_card.x + 16, x1 = scen_card.x + scen_card.width - 16;
    const Rectangle timeline{x0 + 62, 432, x1 - x0 - 62 - 76, 24};

    float applied_h = a.h, applied_c = a.c_rate;
    int find_wait = 0;
    int demo_frames_left = -1;  // the demo screenshot is taken a couple of frames after the end

    while (!WindowShouldClose()) {
        // ---------------- scale the fixed logical layout to the window (letterboxed)
        const float sw = static_cast<float>(GetScreenWidth()), sh = static_cast<float>(GetScreenHeight());
        const float sc = std::min(sw / kW, sh / kH);
        const float ox = (sw - kW * sc) / 2, oy = (sh - kH * sc) / 2;
        SetMouseOffset(static_cast<int>(-ox), static_cast<int>(-oy));
        SetMouseScale(1.0f / sc, 1.0f / sc);
        const Camera2D cam{{ox, oy}, {0, 0}, 0.0f, sc};

        // ---------------- apply settings
        a.c_rate = std::round(a.c_rate * 10.0f) / 10.0f;
        a.h = std::round(a.h / 10.0f) * 10.0f;
        a.duration_min = std::round(a.duration_min);
        bool changed = false;
        if (a.c_rate != applied_c) {
            a.sim->set_c_rate(a.c_rate);
            applied_c = a.c_rate;
            changed = true;
        }
        if (a.h != applied_h) {
            a.sim->set_cooling(a.h);
            applied_h = a.h;
            changed = true;
        }
        if (changed) {
            settings_changed_in_past(a);
            if (a.steady) compute_steady(a);
        }

        // ---------------- actions shared by buttons and keys
        auto toggle_play = [&] {
            a.steady.reset();
            if (a.running) {
                a.running = false;
                return;
            }
            if (a.in_past() && a.branch) start_branch(a);
            if (!a.in_past() && a.sim->time() >= a.duration_s() - 1e-9) a.past_end = true;
            a.running = true;
        };
        auto plus_minute = [&] {
            a.steady.reset();
            if (a.in_past() && a.branch) start_branch(a);
            if (a.in_past()) {  // move forward in the recorded history first
                const double target = a.frames[a.view_index()].time + 60.0;
                if (target < a.last_time() - 1e-9) {
                    a.view_t = target;
                    return;
                }
                const double rest = target - a.last_time();
                go_live(a);
                advance(a, rest);
                return;
            }
            advance(a, 60.0);
        };
        if (IsKeyPressed(KEY_SPACE)) toggle_play();
        if (IsKeyPressed(KEY_RIGHT)) plus_minute();
        if (IsKeyPressed(KEY_R)) reset(a);
        if (IsKeyPressed(KEY_F)) ToggleBorderlessWindowed();

        // ---------------- run: either play back the history or simulate
        if (a.running) {
            const double sim_per_frame = demo ? 15.0 : std::min(GetFrameTime(), 0.1f) * kSpeeds[a.speed_idx];
            if (a.in_past()) {
                a.view_t += sim_per_frame;
                if (a.view_t >= a.last_time()) go_live(a);
            } else {
                a.accum += sim_per_frame;
                const double stop_at = a.past_end ? std::numeric_limits<double>::infinity() : a.duration_s();
                int budget = 600;
                while (a.accum >= kStepS && budget-- > 0) {
                    if (a.sim->time() + kStepS > stop_at + 1e-9) {
                        a.running = false;
                        a.accum = 0.0;
                        a.say(TextFormat("Charge finished after %.0f min. Play continues beyond it.", a.duration_min));
                        break;
                    }
                    advance(a, kStepS);
                    a.accum -= kStepS;
                }
            }
        }

        // ---------------- what is shown: live, a recorded moment, or the steady-state preview
        const Mode mode = a.steady ? Mode::Steady : (a.in_past() ? Mode::Replay : Mode::Live);
        Eigen::VectorXd shown_t;
        std::vector<bpack::CellState> shown_cells;
        bpack::Snapshot shown_snap;
        double shown_time = a.sim->time();
        if (mode == Mode::Replay) {
            const Frame& f = a.frames[a.view_index()];
            shown_t.resize(static_cast<Eigen::Index>(f.t.size()));
            for (size_t k = 0; k < f.t.size(); ++k) shown_t[static_cast<Eigen::Index>(k)] = f.t[k];
            shown_cells = f.cells;
            shown_snap = f.snap;
            shown_time = f.time;
        } else {
            const bpack::Simulation& s = mode == Mode::Steady ? *a.steady : *a.sim;
            shown_t = s.temperature();
            shown_cells = s.cells();
            shown_snap = s.snapshot();
        }
        const double t_lo = t_plate;
        const double t_hi = std::max(std::ceil(shown_snap.t_max_c), t_lo + 5.0);

        double over_since = -1.0;  // first recorded moment above the limit, up to the shown time
        for (const Frame& f : a.frames) {
            if (f.time > shown_time + 1e-9) break;
            if (f.snap.t_max_c > kLimitC) {
                over_since = f.time;
                break;
            }
        }

        // ---------------- mouse: hover / click on cells, seek on the timeline and the chart
        const Vector2 m = GetMousePosition();
        int hover = -1;
        if (m.x >= kMapX && m.x < kMapX + map_w && m.y >= kMapY && m.y < kMapY + map_h)
            hover = grid.cell_at((m.x - kMapX) / kScale * grid.dx, (m.y - kMapY) / kScale * grid.dx);
        for (size_t k = 0; k < bars.size() && hover < 0; ++k)
            if (CheckCollisionPointRec(m, bars[k])) hover = static_cast<int>(k);
        if (hover >= 0 && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            a.sim->toggle_weak(hover);
            settings_changed_in_past(a);
            if (a.steady) compute_steady(a);
            if (mode == Mode::Live) shown_cells = a.sim->cells();
        }
        const Rectangle plot = chart_plot(chart_card);
        const Rectangle timeline_hit{timeline.x - 8, timeline.y - 6, timeline.width + 16, timeline.height + 12};
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
            (CheckCollisionPointRec(m, timeline_hit) || CheckCollisionPointRec(m, plot)))
            a.dragging = true;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) a.dragging = false;
        if (a.dragging) {
            const bool on_chart = CheckCollisionPointRec(m, plot);
            const Rectangle& r = on_chart ? plot : timeline;
            const double f = std::clamp((m.x - r.x) / r.width, 0.0f, 1.0f);
            seek(a, f * chart_t_end(a));
        }

        frame_img = bpack::render_heatmap(grid, shown_t, t_lo, t_hi, 1, nullptr, false);
        UpdateTexture(tex, frame_img.rgb.data());

        // ================================================================ draw
        BeginDrawing();
        ClearBackground(kBg);
        BeginMode2D(cam);

        text("Battery module", 24, 12, 24, kText, true);
        text("electro-thermal simulation · 4S6P, 24 × 21700 Li-ion cells, cold plate underneath",
             24 + text_width("Battery module", 24, true) + 14, 19, 15, kMuted);
        if (GetTime() < a.message_until) text_right(a.message.c_str(), kW - 20, 19, 15, kAccent);
        else text_right("Space play/pause · → +1 min · R reset · F fullscreen · click a cell: weak", kW - 20, 19, 15, kMuted);

        // ---- map
        card(map_card, mode == Mode::Steady ? "TEMPERATURE MAP · STEADY STATE (t → ∞)"
                        : mode == Mode::Replay ? "TEMPERATURE MAP · REPLAY" : "TEMPERATURE MAP · TOP VIEW");
        GuiToggleGroup({map_card.x + map_card.width - 16 - 3 * 92 - 8, map_card.y + 8, 92, 26},
                       "Temperature;Current;No labels", &a.overlay);
        DrawTexturePro(tex, {0, 0, static_cast<float>(grid.nx), static_cast<float>(grid.ny)},
                       {kMapX, kMapY, map_w, map_h}, {0, 0}, 0, WHITE);
        for (int c = 0; c < grid.n_cells(); ++c) {
            const auto& cs = shown_cells[c];
            const Vector2 ctr{kMapX + static_cast<float>(grid.cell_cx(c) / grid.dx) * kScale,
                              kMapY + static_cast<float>(grid.cell_cy(c) / grid.dx) * kScale};
            const float rad = static_cast<float>(grid.cell_radius / grid.dx) * kScale;
            if (cs.weak) DrawRing(ctr, rad - 3, rad + 1, 0, 360, 64, kWeak);
            else if (cs.t_mean_c > kLimitC) DrawRing(ctr, rad - 3, rad + 1, 0, 360, 64, kWarn);
            else DrawRing(ctr, rad - 1, rad, 0, 360, 64, Fade(WHITE, 0.18f));
            if (c == hover) DrawRing(ctr, rad + 2, rad + 4, 0, 360, 64, WHITE);
            if (a.overlay < 2) {
                const char* lbl = a.overlay == 0 ? TextFormat("%.1f°", cs.t_mean_c) : TextFormat("%.1f A", cs.current_a);
                const float tw = text_width(lbl, 16, true);
                DrawRectangleRounded({ctr.x - tw / 2 - 7, ctr.y - 12, tw + 14, 24}, 1.0f, 8, Fade(BLACK, 0.5f));
                text(lbl, ctr.x - tw / 2, ctr.y - 10, 16, WHITE, true);
            }
        }
        const float lgx = kMapX + map_w + 16;  // colour legend
        for (int k = 0; k < static_cast<int>(map_h); ++k) {
            const bpack::Rgb col = bpack::colormap(1.0 - k / map_h);
            DrawRectangle(static_cast<int>(lgx), static_cast<int>(kMapY) + k, 14, 1, Color{col.r, col.g, col.b, 255});
        }
        for (int k = 0; k <= 5; ++k) {
            const double v = t_hi - (t_hi - t_lo) * k / 5.0;
            text(TextFormat("%.0f°", v), lgx + 20, kMapY + map_h * k / 5.0f - 8, 14, kMuted);
        }

        // ---- temperature chart (click or drag on it to go back in time)
        draw_temperature_chart(chart_card, a, mode == Mode::Steady ? a.sim->time() : shown_time);

        // ---- scenario
        card(scen_card, "SCENARIO");
        text("Charging current", x0, 100, 16, kText);
        text_right(TextFormat("%.1fC  ·  %.1f A per cell", a.c_rate, a.c_rate * a.sim->params().cell.capacity_ah),
                   x1, 100, 16, kAccent, true);
        GuiSliderBar({x0, 124, x1 - x0, 14}, nullptr, nullptr, &a.c_rate, 0.0f, 6.0f);
        text("Cooling", x0, 150, 16, kText);
        text(TextFormat("(%s)", cooling_kind(a.h)), x0 + text_width("Cooling", 16) + 8, 150, 16, kMuted);
        text_right(TextFormat("h = %.0f W/m²K", a.h), x1, 150, 16, kAccent, true);
        GuiSliderBar({x0, 174, x1 - x0, 14}, nullptr, nullptr, &a.h, 50.0f, 2000.0f);
        text("Charge duration", x0, 200, 16, kText);
        text_right(TextFormat("%.0f min", a.duration_min), x1, 200, 16, kAccent, true);
        GuiSliderBar({x0, 224, x1 - x0, 14}, nullptr, nullptr, &a.duration_min, 5.0f, 60.0f);
        const float bw3 = (x1 - x0 - 16) / 3;
        if (GuiButton({x0, 258, bw3, 32}, "Set defaults")) {
            a.c_rate = kDefaultCRate;
            a.h = kDefaultH;
            a.duration_min = kDefaultDurationMin;
            for (int c = 0; c < grid.n_cells(); ++c) a.sim->set_weak(c, false);
            settings_changed_in_past(a);
            if (a.steady) compute_steady(a);
            a.say("Defaults: 2C, h = 500 W/m²K, 15 min, no weak cells.");
        }
        if (GuiButton({x0 + bw3 + 8, 258, bw3, 32}, "Find max C-rate")) {
            a.find_pending = true;
            find_wait = 2;
            a.say("Searching for the largest C-rate within the 45° limit…");
        }
        if (GuiButton({x0 + 2 * (bw3 + 8), 258, bw3, 32}, "Save PNG + CSV")) a.say(save_results(a, t_lo, t_hi));

        // ---- time
        card(time_card, "TIME");
        const float bw4 = (x1 - x0 - 24) / 4;
        if (GuiButton({x0, 354, bw4, 32}, a.running ? "Pause" : "Play")) toggle_play();
        if (GuiButton({x0 + bw4 + 8, 354, bw4, 32}, "Reset")) reset(a);
        if (GuiButton({x0 + 2 * (bw4 + 8), 354, bw4, 32}, "+1 min")) plus_minute();
        if (GuiButton({x0 + 3 * (bw4 + 8), 354, bw4, 32}, "Skip to end")) {
            a.steady.reset();
            a.running = false;
            if (a.in_past() && a.branch) start_branch(a);
            go_live(a);
            if (a.sim->time() < a.duration_s()) advance(a, a.duration_s() - a.sim->time());
        }
        text("Speed", x0, 400, 15, kMuted);
        GuiToggleGroup({x0 + 62, 396, 58, 26}, "x1;x10;x50;x100", &a.speed_idx);
        if (GuiButton({x1 - 132, 396, 132, 26}, a.steady ? "Back to live" : "Steady state")) {
            if (a.steady) a.steady.reset();
            else {
                a.running = false;
                compute_steady(a);
            }
        }
        text("History", x0, 435, 15, kMuted);
        draw_timeline(timeline, a, mode == Mode::Replay ? shown_time : a.last_time());
        if (!a.in_past()) GuiDisable();
        if (GuiButton({x1 - 64, 432, 64, 24}, "Live")) go_live(a);
        GuiEnable();

        // ---- module readouts
        card(info_card, "MODULE");
        auto block = [&](float x, float y, const char* label, const char* value, Color vc, const char* note = nullptr) {
            text(label, x, y, 14, kMuted);
            text(value, x, y + 16, 21, vc, true);
            if (note) text(note, x + text_width(value, 21, true) + 8, y + 21, 14, kMuted);
        };
        const float c0 = info_card.x + 16, c1 = info_card.x + info_card.width / 2 + 8;
        const std::string time_str = mode == Mode::Steady ? std::string("steady state")
                                                          : mmss(shown_time) + " / " + mmss(a.duration_s());
        block(c0, 516, mode == Mode::Replay ? "Time (history)" : "Time", time_str.c_str(), kText);
        block(c1, 516, "Module current", TextFormat("%.0f A", a.sim->group_current()), kText,
              TextFormat("%.1fC", a.c_rate));
        const bool over = shown_snap.t_max_c > kLimitC;
        const std::string note = over && mode != Mode::Steady && over_since >= 0
                                     ? "over 45° since " + mmss(over_since)
                                     : (over ? "over 45° limit" : "limit 45°");
        block(c0, 556, "Hottest spot", TextFormat("%.1f °C", shown_snap.t_max_c), over ? kWarn : kText, note.c_str());
        block(c1, 556, "Cell temperatures",
              TextFormat("%.1f – %.1f °C", shown_snap.cell_t_min_c, shown_snap.cell_t_max_c), kText);
        block(c0, 596, "Cell currents", TextFormat("%.1f – %.1f A", shown_snap.cell_i_min_a, shown_snap.cell_i_max_a), kText);
        block(c1, 596, "Total heat", TextFormat("%.1f W", shown_snap.heat_w), kText);

        // ---- currents
        draw_current_chart(cur_card, cur_plot, grid, shown_cells, a.sim->group_current() / grid.cols, t_lo, t_hi, hover);

        // ---- tooltip
        if (hover >= 0) {
            const auto& cs = shown_cells[hover];
            const double nominal = a.sim->group_current() / grid.cols;
            const std::string lines[] = {
                TextFormat("Group %d, cell %d%s", hover / grid.cols + 1, hover % grid.cols + 1, cs.weak ? "  ·  weak" : ""),
                TextFormat("Temperature  %.1f °C", cs.t_mean_c),
                TextFormat("Current  %.2f A  (nominal %.1f A)", cs.current_a, nominal),
                TextFormat("Resistance  %.1f mΩ", cs.resistance_ohm * 1e3),
                TextFormat("Heat  %.2f W", cs.power_w),
                "Click: toggle weak cell (+50% R)",
            };
            float w = 0;
            for (const auto& l : lines) w = std::max(w, text_width(l.c_str(), 15));
            Rectangle tip{m.x + 18, m.y + 18, w + 24, 6 * 21 + 16.0f};
            if (tip.x + tip.width > kW - 8) tip.x = m.x - tip.width - 12;
            if (tip.y + tip.height > kH - 8) tip.y = m.y - tip.height - 12;
            DrawRectangleRounded(tip, 0.12f, 8, Color{32, 36, 46, 245});
            DrawRectangleRoundedLinesEx(tip, 0.12f, 8, 1, kAccent);
            for (int k = 0; k < 6; ++k)
                text(lines[k].c_str(), tip.x + 12, tip.y + 8 + k * 21, 15, k == 5 ? kMuted : kText, k == 0);
        }

        EndMode2D();
        EndDrawing();

        // ---------------- deferred work (after the "searching..." message is on screen)
        if (a.find_pending && --find_wait <= 0) {
            a.find_pending = false;
            const double best = std::floor(find_max_c_rate(a) * 20.0) / 20.0;
            a.c_rate = static_cast<float>(std::floor(best * 10.0) / 10.0);
            a.sim->set_c_rate(a.c_rate);
            applied_c = a.c_rate;
            reset(a);
            a.say(TextFormat("Max C-rate for %.0f min below 45°: %.2fC (set to %.1fC, press Play)", a.duration_min,
                             best, a.c_rate));
        }
        if (demo && demo_frames_left < 0 && a.sim->time() >= a.duration_s() - 1e-9) demo_frames_left = 2;
        if (demo && demo_frames_left >= 0 && demo_frames_left-- == 0) {
            TakeScreenshot("gui_demo.png");
            break;
        }
    }

    UnloadTexture(tex);
    if (g_regular.texture.id != GetFontDefault().texture.id) UnloadFont(g_regular);
    if (g_bold.texture.id != GetFontDefault().texture.id) UnloadFont(g_bold);
    CloseWindow();
    return 0;
}
