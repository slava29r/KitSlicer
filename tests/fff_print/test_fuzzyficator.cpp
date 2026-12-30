#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "libslic3r/GCode/Fuzzyficator.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <algorithm>
#include <string>
#include <vector>

using namespace Slic3r;

namespace {

FullPrintConfig fuzzy_config(bool enabled)
{
    FullPrintConfig config;
    config.fuzzyficator.value = enabled;
    config.fuzzyficator_resolution.value = 0.3;
    config.fuzzyficator_z_min.value = 0.0;
    config.fuzzyficator_z_max.value = 0.3;
    config.fuzzyficator_connect_walls.value = true;
    config.fuzzyficator_speed.value = 0.0;
    config.fuzzyficator_compensate_extrusion.value = true;
    config.fuzzyficator_lower_surface.value = true;
    config.fuzzyficator_top_surface.value = true;
    config.fuzzyficator_bridge_compensation_multiplier.value = 3.0;
    config.fuzzyficator_min_support_distance.value = 0.1;
    config.support_bottom_z_distance.value = 0.4;
    return config;
}

std::vector<std::string> split_lines(const std::string &text)
{
    std::vector<std::string> out;
    std::string cur;
    for (char c : text) {
        if (c == '\n') {
            out.push_back(cur);
            cur.clear();
        } else
            cur.push_back(c);
    }
    if (!cur.empty())
        out.push_back(cur);
    return out;
}

double token_value(const std::string &line, char axis)
{
    std::string cur;
    for (char c : line) {
        if (c == ' ' || c == '\n' || c == '\r') {
            if (!cur.empty() && cur[0] == axis && cur.size() > 1)
                return std::stod(cur.substr(1));
            cur.clear();
        } else
            cur.push_back(c);
    }
    if (!cur.empty() && cur[0] == axis && cur.size() > 1)
        return std::stod(cur.substr(1));
    return 0.0;
}

} // namespace

TEST_CASE("Fuzzyficator disabled leaves the layer untouched", "[Fuzzyficator]")
{
    Fuzzyficator f(fuzzy_config(false));
    const std::string in = "G1 Z0.2\n;TYPE:Top surface\nG1 X0.0000 Y0.0000\nG1 X10.0000 Y0.0000 Z0.2000 E5.0000\n";
    REQUIRE(f.process_layer(in) == in);
}

TEST_CASE("Fuzzyficator displaces Z on top surfaces by resolution", "[Fuzzyficator]")
{
    Fuzzyficator f(fuzzy_config(true));
    const std::string in =
        "G1 Z0.2\n"
        ";TYPE:Top surface\n"
        "G1 X0.0000 Y0.0000\n"
        "G1 X10.0000 Y0.0000 Z0.2000 E5.0000\n";
    const auto lines = split_lines(f.process_layer(in));
    int g1x = 0;
    for (const auto &l : lines)
        if (l.rfind("G1 X", 0) == 0)
            ++g1x;
    // 10 mm / 0.3 mm resolution -> 33 segments, plus the travel line.
    REQUIRE(g1x > 30);
    // First/last segments connect to the walls at the layer height.
    REQUIRE(std::abs(token_value(lines[3], 'Z') - 0.2) < 1e-9);
    REQUIRE(std::abs(token_value(lines[lines.size() - 2], 'Z') - 0.2) < 1e-9);
    // Intermediate segments stay within [z_min, z_max] above the layer height.
    for (const auto &l : lines)
        if (l.rfind("G1 X", 0) == 0 && l.find(" E") != std::string::npos) {
            const double z = token_value(l, 'Z');
            REQUIRE(z >= 0.2);
            REQUIRE(z <= 0.5001);
        }
}
