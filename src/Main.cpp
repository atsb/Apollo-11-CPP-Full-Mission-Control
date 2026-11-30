#include "Ephemeris.h"
#include "Flight.h"
#include "Spacecraft.h"
#include "MissionSnapshots.h"
#include <fstream>
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

// APOLLO_WEB_PORT_V1

#include <algorithm>
#include <cctype>
#include <cmath>
#include <deque>
#include <format>
#include <iostream>
#include <memory>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
using namespace apollo;

#ifdef __EMSCRIPTEN__
std::deque<std::string> webCommands;
#endif
enum class View
{
    luminary,
    comanche,
    flight
};
constexpr SDL_Color paper{221, 233, 224, 255}, muted{147, 172, 163, 255}, green{142, 246, 183, 255},
    amber{252, 192, 112, 255}, line{57, 79, 72, 255};

void color(SDL_Renderer* renderer, SDL_Color ink)
{
    SDL_SetRenderDrawColor(renderer, ink.r, ink.g, ink.b, ink.a);
}
void label(SDL_Renderer* renderer, float x, float y, const std::string& value,
           SDL_Color ink = paper)
{
    color(renderer, ink);
    SDL_RenderDebugText(renderer, x, y, value.c_str());
}
void rule(SDL_Renderer* renderer, float y)
{
    color(renderer, line);
    SDL_RenderLine(renderer, 20, y, 940, y);
}

struct Console
{
    explicit Console(FlightComputer& computer) : flight(computer)
    {
    }
    View view{View::flight};
    ComancheLoad load{example_load()};
    bool example{true}, running{true}, quit{};
    double elapsed{}, speed{1};
    FlightComputer& flight;
    FlightLab lab;
    std::deque<float> history;
    std::ofstream telemetry;
    std::array<unsigned, 3> last_alarms{};
    unsigned history_ticks{};
    void advance()
    {
        lab.step(flight);
        const auto alarms = flight.alarms();
        if (alarms != last_alarms)
        {
            last_alarms = alarms;
            if (alarms[0] || alarms[1] || alarms[2])
                note(std::format("AGC alarms {:05o} {:05o} {:05o}", alarms[0], alarms[1],
                                 alarms[2]));
        }
        if (telemetry.is_open() && flight.centiseconds() % 10 == 0)
        {
            const auto& st = lab.plant().state();
            telemetry << flight.centiseconds() << ','
                      << (flight.rope_mode() ? std::to_string(flight.machine_cycles())
                                             : std::string{})
                      << ',' << flight.display().digits() << ',' << flight.channel(011) << ','
                      << alarms[0] << ',' << lab.active();
            if (lab.active())
                telemetry << ',' << st.altitude << ',' << st.vertical_speed << ','
                          << st.horizontal_speed << ',' << st.fuel << ',' << st.thrust << ','
                          << st.pitch;
            else
                telemetry << ",,,,,,";
            telemetry << '\n';
            if (!telemetry)
                throw std::runtime_error("Telemetry write failed.");
        }
        if (lab.active() && ++history_ticks % 100 == 0)
        {
            history.push_back(static_cast<float>(lab.plant().state().altitude));
            if (history.size() > 220)
                history.pop_front();
        }
    }
    std::deque<std::string> log;
    std::string input;
    std::string previous;
    void note(std::string message)
    {
        log.push_back(std::move(message));
        if (log.size() > 4)
        {
            log.pop_front();
        }
    }

    void command(std::string entry)
    {
        std::istringstream args(entry);
        std::string cmd;
        if (!(args >> cmd))
        {
            return;
        }
        auto finish = [&]
        {
            std::string extra;
            if (args >> extra)
            {
                throw std::invalid_argument("Unexpected argument: " + extra);
            }
        };
        auto numeric = [&](double low, double high)
        {
            double value{};
            if (!(args >> value) || !std::isfinite(value) || value < low || value > high)
            {
                throw std::invalid_argument(
                    std::format("Expected a number in [{}, {}].", low, high));
            }
            finish();
            return value;
        };
        if (cmd == "quit")
        {
            finish();
            quit = true;
            return;
        }
        if (cmd == "help")
        {
            note("mission p12|p63 [native|rope] | boot lm|cm | rope lm|cm | key V35E | pro");
            note("sim ascent|descent [ALT VR VT] | sim pitch DEG | sim throttle 0..1 | sim off");
            note("sim auto on|off | sim radar on|off (rope) | telemetry PATH | telemetry off");
            note(
                "run | pause | step | speed FACTOR | input CH WORD [MASK] | channel CH | help-more");
            return;
        }
        if (cmd == "help-more")
        {
            note("cycles | erasable ADDR | save-erasable PATH | load-erasable PATH (rope)");
            note(
                "save-state PATH | load-state PATH | load-nassp PATH | load-imu-ground PATH (rope)");
            note("radar-load on|off|status | counter ADDR TYPE | ephem lm|cm | seek SECONDS");
            note("sim align 9 axis components | load PATH (ephemeris) | quit | help");
            return;
        }
        if (cmd == "mission")
        {
            std::string program, mode = "rope";
            if (!(args >> program) || (program != "p12" && program != "p63"))
                throw std::invalid_argument("Select p12 or p63.");
            if (args >> std::ws && !args.eof())
                args >> mode;
            if (mode != "native" && mode != "rope")
                throw std::invalid_argument("Select native or rope.");
            finish();
            lab.stop();
            history.clear();
            telemetry.close();
            telemetry.clear();
            running = false;
            if (mode == "rope")
                flight.boot_rope(Vehicle::lunar_module);
            else
                flight.boot(Vehicle::lunar_module);
            flight.load_nassp_text(program == "p12" ? liftoff_lm : pdi_lm);
            view = View::flight;
            speed = 1;
            note("Saved AGC state loaded; spacecraft disconnected. Type run to resume.");
            return;
        }
        if (cmd == "telemetry")
        {
            std::string path;
            std::getline(args >> std::ws, path);
            if (path.empty())
                throw std::invalid_argument("Expected output CSV path or off.");
            telemetry.close();
            telemetry.clear();
            if (path == "off")
            {
                note("Telemetry logging stopped.");
                return;
            }
            telemetry.open(path, std::ios::out | std::ios::trunc);
            if (!telemetry)
            {
                telemetry.clear();
                throw std::runtime_error("Cannot open telemetry file.");
            }
            telemetry
                << "agc_centiseconds,machine_cycles,dsky,channel011_decimal,alarm_word_decimal,plant_active,altitude_m,vertical_mps,horizontal_mps,fuel_kg,thrust_N,pitch_deg\n";
            note("Telemetry logging at 10 Hz simulated time.");
            return;
        }
        if (cmd == "sim")
        {
            std::string mode;
            args >> mode;
            if (mode == "off")
            {
                finish();
                if (lab.radar_feedback() && flight.rope_mode())
                    flight.set_ideal_radar(std::nullopt);
                lab.set_radar_feedback(false);
                lab.stop();
                note("Plant disconnected.");
                return;
            }
            if (mode == "ascent" || mode == "descent")
            {
                const bool ascent = mode == "ascent";
                double altitude = ascent ? 0 : 15000, radial = ascent ? 0 : -15,
                       tangential = ascent ? 0 : 1680;
                if (args >> std::ws && !args.eof())
                {
                    if (!(args >> altitude >> radial >> tangential))
                        throw std::invalid_argument(
                            "Expected altitude (m), radial and tangential speed (m/s).");
                }
                finish();
                lab.start(flight, ascent ? Stage::ascent : Stage::descent, altitude, radial,
                          tangential);
                history.clear();
                history_ticks = 0;
                view = View::flight;
                running = false;
                note("Experimental plant armed; type run. Initial state is synthetic.");
                return;
            }
            if (!lab.active())
                throw std::invalid_argument("Initialise sim ascent or sim descent first.");
            if (mode == "pitch")
                lab.plant().set_pitch(numeric(-180, 180));
            else if (mode == "align")
            {
                std::array<Vector, 3> axes{};
                for (auto& axis : axes)
                    if (!(args >> axis.x >> axis.y >> axis.z))
                        throw std::invalid_argument(
                            "Expected nine axis components, in X/Y/Z platform order.");
                finish();
                lab.plant().set_alignment(axes);
            }
            else if (mode == "throttle")
            {
                lab.plant().set_throttle(numeric(0, 1));
                lab.set_auto_throttle(false);
            }
            else if (mode == "radar")
            {
                std::string value;
                if (!(args >> value) || (value != "on" && value != "off"))
                    throw std::invalid_argument("Expected on or off.");
                finish();
                if (!flight.rope_mode())
                    throw std::logic_error("Ideal radar feedback requires rope mode.");
                lab.set_radar_feedback(value == "on");
                if (value == "off")
                    flight.set_ideal_radar(std::nullopt);
            }
            else if (mode == "auto")
            {
                std::string value;
                if (!(args >> value) || (value != "on" && value != "off"))
                    throw std::invalid_argument("Expected on or off.");
                finish();
                lab.set_auto_throttle(value == "on");
            }
            else
                throw std::invalid_argument(
                    "Expected ascent|descent|pitch|align|throttle|auto|radar|off.");
            return;
        }
        if (cmd == "boot" || cmd == "rope" || cmd == "ephem")
        {
            std::string model;
            if (!(args >> model) || (model != "lm" && model != "cm"))
            {
                throw std::invalid_argument("Select cm or lm.");
            }
            lab.stop();
            history.clear();
            telemetry.close();
            telemetry.clear();
            if (cmd == "boot")
            {
                std::string pad;
                std::getline(args >> std::ws, pad);
                flight.boot(model == "lm" ? Vehicle::lunar_module : Vehicle::command_module, pad);
                view = View::flight;
                speed = 1;
            }
            else if (cmd == "rope")
            {
                finish();
                flight.boot_rope(model == "lm" ? Vehicle::lunar_module : Vehicle::command_module);
                view = View::flight;
                speed = 1;
            }
            else
            {
                finish();
                view = model == "lm" ? View::luminary : View::comanche;
            }
            elapsed = 0;
            running = true;
            return;
        }
        if (cmd == "radar-load")
        {
            if (view != View::flight || !flight.rope_mode() ||
                flight.vehicle() != Vehicle::lunar_module)
                throw std::invalid_argument("Select rope lm first.");
            std::string mode;
            if (!(args >> mode) || (mode != "on" && mode != "off" && mode != "status"))
                throw std::invalid_argument("Expected on, off or status.");
            finish();
            if (mode != "status")
                flight.set_radar_load(mode == "on");
            note(std::format("Synthetic radar load: {}; pulses: {}",
                             flight.radar_load_enabled() ? "on" : "off", flight.radar_pulses()));
            return;
        }
        if (cmd == "cycles" || cmd == "erasable" || cmd == "save-erasable" ||
            cmd == "load-erasable" || cmd == "save-state" || cmd == "load-state" ||
            cmd == "load-nassp" || cmd == "load-imu-ground")
        {
            if (view != View::flight)
                throw std::invalid_argument("Boot a flight program first.");
            if (cmd != "save-state" && cmd != "load-state" && cmd != "load-nassp" &&
                !flight.rope_mode())
                throw std::invalid_argument("Select rope mode first.");
            if (cmd == "cycles")
            {
                finish();
                note(std::format("Machine cycles: {}", flight.machine_cycles()));
            }
            else if (cmd == "erasable")
            {
                unsigned address{};
                if (!(args >> std::oct >> address))
                    throw std::invalid_argument("Expected octal address.");
                finish();
                note(std::format("Erasable {:04o}: {:06o}", address, flight.erasable(address)));
            }
            else
            {
                std::string path;
                std::getline(args >> std::ws, path);
                if (path.empty())
                    throw std::invalid_argument("Expected an image path.");
                if (lab.active())
                    throw std::invalid_argument(
                        "Disconnect the plant with sim off before state operations; plant checkpoints are not implemented.");
                running = false;
                if (cmd == "save-erasable")
                    flight.save_erasable(path);
                else if (cmd == "load-erasable")
                    flight.load_erasable(path);
                else if (cmd == "save-state")
                    flight.save_checkpoint(path);
                else if (cmd == "load-nassp")
                    flight.load_nassp(path);
                else if (cmd == "load-imu-ground")
                    flight.load_imu_ground(path);
                else
                    flight.load_checkpoint(path);
                note("State operation completed; execution paused.");
            }
            return;
        }
        if (cmd == "key" || cmd == "pro")
        {
            if (view != View::flight)
                throw std::invalid_argument("Boot a flight program first.");
            if (cmd == "pro")
            {
                unsigned hold = 50;
                if (args >> std::ws && !args.eof())
                {
                    if (!(args >> hold))
                        throw std::invalid_argument("Expected PRO hold in centiseconds.");
                    finish();
                }
                flight.proceed(hold);
            }
            else
            {
                std::string keys;
                if (!(args >> keys))
                    throw std::invalid_argument("Enter a DSKY key sequence.");
                finish();
                flight.enqueue(keys);
            }
            return;
        }
        if (cmd == "input" || cmd == "counter" || cmd == "channel")
        {
            if (view != View::flight)
                throw std::invalid_argument("Boot a flight program first.");
            unsigned address{}, value{}, mask = 077777;
            if (!(args >> std::oct >> address))
                throw std::invalid_argument("Expected an octal address.");
            if (cmd == "channel")
            {
                finish();
                note(std::format("Last output {:03o}: {:05o}", address, flight.channel(address)));
            }
            else
            {
                if (!(args >> value))
                    throw std::invalid_argument("Expected an octal value.");
                if (cmd == "input" && args >> std::ws && !args.eof())
                {
                    if (!(args >> mask))
                        throw std::invalid_argument("Expected an octal mask.");
                }
                finish();
                if (cmd == "input")
                    flight.input(address, value, mask);
                else
                    flight.increment_counter(address, value);
            }
            return;
        }
        if (cmd == "run" || cmd == "pause")
        {
            finish();
            running = cmd == "run";
        }
        else if (cmd == "step")
        {
            finish();
            running = false;
            if (view == View::flight)
                advance();
            else
                elapsed += .01;
        }
        else if (cmd == "seek")
        {
            if (view == View::flight)
                throw std::invalid_argument("Seek is available for ephemeris calculations.");
            elapsed = numeric(0, 31536000);
        }
        else if (cmd == "speed")
        {
            speed = numeric(.01, view == View::flight ? 10 : 86400);
        }
        else if (cmd == "load")
        {
            std::string path;
            std::getline(args >> std::ws, path);
            auto candidate = read_load(path);
            load = candidate;
            example = false;
            lab.stop();
            view = View::comanche;
            note("Comanche prelaunch data loaded.");
        }
        else
        {
            throw std::invalid_argument("Unknown command. Type help for commands.");
        }
    }
};

void vectors(SDL_Renderer* r, Vector moon, Vector sun)
{
    constexpr float x = 575, y = 172, radius = 73;
    color(r, line);
    SDL_RenderLine(r, x - radius - 4, y, x + radius + 4, y);
    SDL_RenderLine(r, x, y - radius - 4, x, y + radius + 4);
    std::array<SDL_FPoint, 65> circle{};
    for (unsigned i = 0; i < circle.size(); ++i)
    {
        const auto angle = 2.0 * std::numbers::pi * i / (circle.size() - 1);
        circle[i] = {x + radius * static_cast<float>(std::cos(angle)),
                     y + radius * static_cast<float>(std::sin(angle))};
    }
    SDL_RenderLines(r, circle.data(), static_cast<int>(circle.size()));
    auto arrow = [&](Vector v, SDL_Color ink, const char* id)
    {
        const double norm = length(v);
        if (norm == 0 || !std::isfinite(norm))
        {
            return;
        }
        const float dx = radius * static_cast<float>(v.x / norm),
                    dy = -radius * static_cast<float>(v.y / norm);
        color(r, ink);
        SDL_RenderLine(r, x, y, x + dx, y + dy);
        label(r, x + dx + 3, y + dy, id, ink);
    };
    arrow(sun, amber, "S");
    arrow(moon, green, "M");
    label(r, 510, 269, "XY projection", muted);
}

void native_panel(SDL_Renderer* r, const Console& c)
{
    const bool lm = c.view == View::luminary;
    label(r, 22, 60, lm ? "LUMINARY 099   /   LSPOS" : "COMANCHE 055   /   LSPOS + LUNVEL", green);
    label(r, 22, 82,
          std::format("{}   {:12.2f} s    {:g}x", c.running ? "RUNNING" : "PAUSED ", c.elapsed,
                      c.speed));
    label(r, 22, 106, lm ? "Epoch  1969-07-01 00:00" : "Epoch  Ground elapsed time", muted);
    Vector moon, sun;
    auto row = [&](int y, const std::string& name, Vector v)
    {
        label(r, 22, static_cast<float>(y), name, muted);
        label(r, 22, static_cast<float>(y + 15),
              std::format("{: .8f}   {: .8f}   {: .8f}", v.x, v.y, v.z));
    };
    if (lm)
    {
        const auto state = luminary_positions(c.elapsed / 86400.0);
        moon = state.moon;
        sun = state.sun;
        row(146, "MOON   /   unit vector", moon);
        row(202, "SUN    /   unit vector", sun);
        label(r, 22, 268, "1969-70 controlled constants", muted);
    }
    else
    {
        const auto state = comanche_positions(c.load, c.elapsed);
        moon = state.moon_m;
        sun = state.sun_m;
        row(138, "MOON   /   million km", moon * 1e-9);
        row(183, "SUN    /   million km", sun * 1e-9);
        row(228, "MOON VELOCITY   /   km/s", state.moon_mps * .001);
        label(r, 22, 275, c.example ? "Synthetic prelaunch load" : "User prelaunch load", amber);
    }
    vectors(r, moon, sun);
}

void flight_panel(SDL_Renderer* r, const Console& console)
{
    const auto& flight = console.flight;
    label(r, 22, 60,
          flight.vehicle() == Vehicle::command_module
              ? (flight.rope_mode() ? "COMANCHE 055 / ROPE" : "COMANCHE 055 / NATIVE")
              : (flight.rope_mode() ? "LUMINARY 099 / ROPE" : "LUMINARY 099 / NATIVE"),
          green);
    label(r, 22, 82,
          std::format("{}    {:.2f} seconds   {:g}x", console.running ? "RUNNING" : "PAUSED",
                      flight.centiseconds() * .01, console.speed),
          muted);
    const auto& panel = flight.display();
    const auto digits = panel.digits();
    label(r, 22, 119,
          std::format("PROG  {}       VERB  {}       NOUN  {}", digits.substr(0, 2),
                      digits.substr(2, 2), digits.substr(4, 2)),
          green);
    for (unsigned i = 0; i < 3; ++i)
    {
        label(r, 22, 160.0f + i * 31,
              std::format("R{}    {}{}", i + 1, panel.sign(i), digits.substr(6 + i * 5, 5)), green);
    }
    label(r, 328, 160, std::format("Channel 011     {:05o}", panel.indicators()), muted);
    label(r, 328, 191, std::format("Relay 12 bits   {:04o}", panel.lamps()), muted);
    label(r, 328, 222, std::format("Channel 163     {:05o}", flight.channel(0163)), muted);
    label(r, 22, 270, "key V35E   /   lamp test       pro   /   proceed", muted);
}

void spacecraft_panel(SDL_Renderer* r, const Console& c)
{
    color(r, line);
    SDL_RenderLine(r, 520, 56, 520, 342);
    label(r, 540, 60, "SPACECRAFT / EXPERIMENTAL", amber);
    if (!c.lab.active())
    {
        label(r, 540, 88, "OFFLINE - sim ascent or sim descent", muted);
        return;
    }
    const auto& st = c.lab.plant().state();
    label(r, 540, 82,
          std::format("{} | {}", c.lab.plant().stage() == Stage::ascent ? "APS" : "DPS",
                      st.crashed   ? "IMPACT"
                      : st.contact ? "SURFACE"
                                   : "FLIGHT"),
          green);
    label(r, 540, 108, std::format("ALTITUDE   {:12.1f} m", st.altitude));
    label(r, 540, 126, std::format("VERT SPD   {:12.2f} m/s", st.vertical_speed));
    label(r, 540, 144, std::format("HORIZ SPD  {:12.2f} m/s", st.horizontal_speed));
    label(r, 540, 162, std::format("MASS       {:12.1f} kg", st.dry_mass + st.fuel));
    label(r, 540, 180, std::format("FUEL       {:12.1f} kg", st.fuel));
    label(r, 540, 198, std::format("THRUST     {:12.2f} kN", st.thrust / 1000),
          st.engine_command ? green : muted);
    label(r, 540, 216, std::format("PITCH      {:12.1f} deg (ideal)", st.pitch));
    label(r, 540, 234,
          std::format("THROTTLE   {:12.1f}% {}", st.throttle * 100,
                      c.lab.auto_throttle() ? "AGC*" : "MANUAL"));
    label(
        r, 540, 252,
        std::format("PIPA       {} {} {}", st.pipa_counts[0], st.pipa_counts[1], st.pipa_counts[2]),
        muted);
    label(r, 540, 270,
          st.radar_range_m ? std::format("IDEAL RADAR {:9.1f} m {}", *st.radar_range_m,
                                         c.lab.radar_feedback() ? "FEEDBACK" : "DISPLAY")
                           : "IDEAL RADAR NO RETURN",
          muted);
    label(r, 540, 286, "ALTITUDE HISTORY / last 220 s", muted);
    if (c.history.size() > 1)
    {
        const float maxalt = std::max(1.f, *std::max_element(c.history.begin(), c.history.end()));
        color(r, line);
        SDL_RenderLine(r, 540, 328, 925, 328);
        color(r, green);
        for (std::size_t i = 1; i < c.history.size(); ++i)
        {
            auto y = [&](std::size_t j) { return 328.f - 30.f * c.history[j] / maxalt; };
            SDL_RenderLine(r, 540.f + 385.f * float(i - 1) / 219.f, y(i - 1),
                           540.f + 385.f * float(i) / 219.f, y(i));
        }
    }
}
void draw(SDL_Renderer* r, const Console& c)
{
    color(r, {17, 29, 26, 255});
    SDL_RenderClear(r);
    label(r, 22, 21, "APOLLO 11 / MISSION CONTROL", paper);
    rule(r, 43);
    if (c.view == View::flight)
    {
        flight_panel(r, c);
        spacecraft_panel(r, c);
        label(r, 22, 290,
              std::format("RCS 005 {:03o} 006 {:03o} | THRUST {:05o}", c.flight.channel(005),
                          c.flight.channel(006), c.flight.channel(014)),
              muted);
        label(r, 22, 308,
              std::format("DOWNLINK 034 {:05o} 035 {:05o}", c.flight.channel(034),
                          c.flight.channel(035)),
              muted);
        const auto alarms = c.flight.alarms();
        label(r, 22, 244,
              std::format("ALARMS {:05o} {:05o} {:05o}", alarms[0], alarms[1], alarms[2]),
              (alarms[0] || alarms[1] || alarms[2]) ? amber : muted);
        label(r, 22, 326,
              c.lab.active() ? "PIPA active / ideal range optional / RCS not coupled"
                             : "Type sim ascent or sim descent to connect plant",
              amber);
    }
    else
        native_panel(r, c);
    rule(r, 350);
    label(r, 22, 365, "EVENT LOG", muted);
    for (std::size_t i = 0; i < c.log.size(); ++i)
        label(r, 22, 385.f + static_cast<float>(i) * 18, c.log[i].substr(0, 111), paper);
    rule(r, 464);
    const auto visible = c.input.size() > 108 ? c.input.substr(c.input.size() - 108) : c.input;
    label(r, 22, 482, "> " + visible + "_", green);
    label(r, 22, 521,
          "HELP | MISSION P12 ROPE | MISSION P63 NATIVE | SIM ASCENT | RUN | PAUSE | STEP", muted);
    SDL_RenderPresent(r);
}

void submitCommand(Console& console, double& tick_credit)
{
    console.previous = console.input;
    console.note("> " + console.input);
    try
    {
        console.command(console.input);
        tick_credit = 0;
    }
    catch (const std::exception& error)
    {
        console.note(error.what());
    }
    console.input.clear();
}

int application(int argc)
{
#ifdef __EMSCRIPTEN__
    static
#endif
    std::unique_ptr<SDL_Window, decltype(&SDL_DestroyWindow)> window(
        SDL_CreateWindow("Apollo 11 | Mission Control", 1440, 840, SDL_WINDOW_RESIZABLE),
        SDL_DestroyWindow);
    if (!window)
    {
        throw std::runtime_error(SDL_GetError());
    }
#ifdef __EMSCRIPTEN__
    static
#endif
    std::unique_ptr<SDL_Renderer, decltype(&SDL_DestroyRenderer)> renderer(
        SDL_CreateRenderer(window.get(), nullptr), SDL_DestroyRenderer);
    if (!renderer ||
        !SDL_SetRenderLogicalPresentation(renderer.get(), 960, 560,
                                          SDL_LOGICAL_PRESENTATION_LETTERBOX) ||
        !SDL_StartTextInput(window.get()))
    {
        throw std::runtime_error(SDL_GetError());
    }

#ifdef __EMSCRIPTEN__
    static
#endif
    FlightComputer flight(
#ifdef __EMSCRIPTEN__
        std::filesystem::path("/data")
#else
        std::filesystem::path(SDL_GetBasePath()) / "data"
#endif
    );
#ifdef __EMSCRIPTEN__
    static
#endif
    Console console(flight);
    console.note("Type key V35E to test the DSKY lamps. Type help for controls.");
    if (argc != 1)
        throw std::invalid_argument("Usage: ApolloConsole");
#ifdef __EMSCRIPTEN__
    static
#endif
    double tick_credit = 0;
#ifdef __EMSCRIPTEN__
    static
#endif
    auto last = SDL_GetTicksNS();
#ifdef __EMSCRIPTEN__
    emscripten_set_main_loop(+[]()
#else
    do
#endif
    {
        const auto ticks = SDL_GetTicksNS();
        const double delta =
#ifdef __EMSCRIPTEN__
            std::min(static_cast<double>(ticks - last) * 1e-9, 0.25);
#else
            static_cast<double>(ticks - last) * 1e-9;
#endif
        last = ticks;
        if (console.running && console.view == View::flight)
        {
            tick_credit += delta * 100.0 * console.speed;
#ifdef __EMSCRIPTEN__
            tick_credit = std::min(tick_credit, 100.0);
#endif
            const auto steps = static_cast<unsigned>(std::min(tick_credit, 100.0));
            try
            {
                for (unsigned i = 0; i < steps; ++i)
                    console.advance();
                tick_credit -= steps;
            }
            catch (const std::exception& error)
            {
                console.running = false;
                tick_credit = 0;
                console.note(error.what());
            }
        }
        else if (console.running)
        {
            console.elapsed += delta * console.speed;
        }
        #ifdef __EMSCRIPTEN__
        while (!webCommands.empty() && !console.quit)
        {
            console.input = std::move(webCommands.front());
            webCommands.pop_front();
            submitCommand(console, tick_credit);
        }
#endif
        SDL_Event e;
        while (SDL_PollEvent(&e))
        {
            if (e.type == SDL_EVENT_QUIT)
            {
                console.quit = true;
            }
            if (e.type == SDL_EVENT_TEXT_INPUT && console.input.size() < 256)
            {
                console.input += e.text.text;
            }
            if (e.type != SDL_EVENT_KEY_DOWN)
            {
                continue;
            }
            if (e.key.key == SDLK_BACKSPACE && !console.input.empty())
            {
                auto index = console.input.size() - 1;
                while (index && (static_cast<unsigned char>(console.input[index]) & 0xc0) == 0x80)
                {
                    --index;
                }
                console.input.erase(index);
            }
            if (e.key.key == SDLK_UP)
            {
                console.input = console.previous;
            }
            if (e.key.key == SDLK_ESCAPE)
            {
                console.input.clear();
            }
            if (e.key.key == SDLK_RETURN || e.key.key == SDLK_KP_ENTER)
            {
                submitCommand(console, tick_credit);
            }
        }
        draw(renderer.get(), console);
#ifdef __EMSCRIPTEN__
        if (console.quit)
        {
            console.telemetry.close();
            SDL_StopTextInput(window.get());
            emscripten_cancel_main_loop();
        }
    }, 0, true);
#else
        SDL_Delay(12);
    } while (!console.quit);
#endif
    return 0;
}
} // namespace

#ifdef __EMSCRIPTEN__
extern "C" EMSCRIPTEN_KEEPALIVE int ApolloSubmitCommand(const char* command)
{
    if (!command || webCommands.size() >= 32)
        return 0;
    std::string entry(command);
    if (entry.empty() || entry.size() > 256)
        return 0;
    webCommands.push_back(std::move(entry));
    return 1;
}
#endif
int main(int argc, char**)
{
    #ifdef __EMSCRIPTEN__
    SDL_SetHint(SDL_HINT_EMSCRIPTEN_KEYBOARD_ELEMENT, "#canvas");
#endif
    if (!SDL_Init(SDL_INIT_VIDEO))
    {
        std::cerr << SDL_GetError() << '\n';
        return 1;
    }
    int result = 1;
    try
    {
        result = application(argc);
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
    }
    SDL_Quit();
    return result;
}
