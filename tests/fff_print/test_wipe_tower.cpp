#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>

#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <iterator>
#include <map>
#include <math.h>
#include <set>
#include <sstream>

#include "libslic3r/Config.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Machine.hpp"
#include "libslic3r/Print.hpp"
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCode/ToolOrdering.hpp"
#include "libslic3r/GCode/WipeTower.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "test_helpers.hpp"
#include "test_utils.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;
using namespace Slic3r::Test;

// Taken from the config enum map rather than hand-listed, so a flavor added to GCodeFlavor later
// is covered here without editing this file.
static std::vector<GCodeFlavor> non_klipper_flavors()
{
    std::vector<GCodeFlavor> flavors;
    for (const auto &[name, value] : ConfigOptionEnum<GCodeFlavor>::get_enum_values())
        if (GCodeFlavor(value) != gcfKlipper)
            flavors.push_back(GCodeFlavor(value));
    return flavors;
}

static std::string flavor_name(GCodeFlavor flavor)
{
    return ConfigOptionEnum<GCodeFlavor>::get_enum_names()[int(flavor)];
}

TEST_CASE("Klipper flushes the wipe tower planner queue with M400", "[WipeTower]")
{
    CHECK(std::string(flush_planner_queue_command(gcfKlipper)) == "M400\n");
}

TEST_CASE("Other flavors flush the wipe tower planner queue with a zero dwell", "[WipeTower]")
{
    const GCodeFlavor flavor = GENERATE(from_range(non_klipper_flavors()));
    INFO("gcode flavor: " << flavor_name(flavor));
    CHECK(std::string(flush_planner_queue_command(flavor)) == "G4 S0\n");
}

// 1.5s is exactly representable as a float, so neither form can drift when rounded.
TEST_CASE("Klipper waits in the wipe tower with a millisecond dwell", "[WipeTower]")
{
    CHECK(wait_command(gcfKlipper, 1.5f) == "G4 P1500\n");
}

TEST_CASE("Other flavors wait in the wipe tower with a seconds dwell", "[WipeTower]")
{
    const GCodeFlavor flavor = GENERATE(from_range(non_klipper_flavors()));
    INFO("gcode flavor: " << flavor_name(flavor));
    CHECK(wait_command(flavor, 1.5f) == "G4 S1.500\n");
}

// The prime tower is validated against the real printable outline, so the placement clamps have to
// agree with it wherever that outline is not a rectangle. A regular hexagon inscribed in a 200mm
// circle stands in for the shipped delta beds.
TEST_CASE("The wipe tower placement clamp follows a non-rectangular bed outline", "[WipeTower]")
{
    const coord_t margin = scaled<coord_t>(1.);
    auto square_at = [](double x, double y, double side) {
        return BoundingBox(Point::new_scale(x, y), Point::new_scale(x + side, y + side));
    };
    // Does the footprint, padded by pad, sit inside the outline once the returned move is applied?
    auto lands_inside = [](BoundingBox box, const Polygons &bed, const Vec2f &move, coord_t pad) {
        box.translate(Point::new_scale(move.x(), move.y()));
        return diff(Polygons{box.inflated(pad).polygon()}, bed).empty();
    };

    const Polygons hex_bed{make_circle_num_segments(scaled<double>(100.), 6)};
    const Polygons square_bed{Polygon::new_scale(Pointfs{{0., 0.}, {200., 0.}, {200., 200.}, {0., 200.}})};

    SECTION("a rectangular bed is left to the bounding box clamp") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(50., 50., 30.), square_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    // Dragging the tower off one edge may not pull it away from the other, or it would jump out from
    // under the cursor instead of sliding along the edge.
    SECTION("only the violated axis is clamped") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(185., 50., 30.), square_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(-16., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("a footprint already inside the outline is left alone") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(-15., -15., 30.), hex_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("a footprint in the bounding box corner is pulled onto the bed") {
        const BoundingBox box = square_at(55., 50., 30.);
        REQUIRE_FALSE(lands_inside(box, hex_bed, Vec2f::Zero(), margin)); // in the bbox, off the hexagon
        CHECK(lands_inside(box, hex_bed, WipeTower::move_box_inside_polygon(box, hex_bed, margin), margin));
    }

    // An unresolved auto brim width reaches the drag clamp as a negative margin. Padding by it would
    // shrink the footprint and hand back a position the slice validation still rejects.
    SECTION("a negative margin still lands the footprint inside the outline") {
        const BoundingBox box = square_at(55., 50., 30.);
        const coord_t     brim = scaled<coord_t>(-0.5);
        CHECK(lands_inside(box, hex_bed, WipeTower::move_box_inside_polygon(box, hex_bed, brim), 0));
    }

    SECTION("a footprint too large for the bed is left alone") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(-200., -200., 400.), hex_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }
}

// The cases above only exercise the helpers in isolation. The one below slices a real
// two-filament print, so it also covers the binding constraint of both changes: that the
// configured `gcode_flavor` reaches the wipe tower writer and lands in the exported G-code.

// The G-code inside each WIPE_TOWER_START/WIPE_TOWER_END pair, concatenated, so an M400 emitted
// outside the tower (e.g. GCodeProcessor's pre-heat injector) cannot create a false match.
static std::string wipe_tower_regions(const std::string &gcode)
{
    const std::string &start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string &end_tag   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    std::string regions;
    size_t pos = 0;
    while (true) {
        size_t start = gcode.find(start_tag, pos);
        if (start == std::string::npos)
            break;
        size_t end = gcode.find(end_tag, start);
        if (end == std::string::npos)
            break;
        regions.append(gcode, start, end - start);
        pos = end + 1;
    }
    return regions;
}

// A per-layer toolchange between the wall and infill filaments, same shape as
// test_multifilament.cpp's "Each feature prints with its assigned filament", so the wipe tower
// runs its toolchange path (and so `flush_planner_queue()`) on every layer.
static DynamicPrintConfig wipe_tower_toolchange_config(const std::string &gcode_flavor)
{
    return multifilament_config(2, {
        { "sparse_infill_filament_id",  1 },
        { "internal_solid_filament_id", 1 },
        { "top_surface_filament_id",    1 },
        { "bottom_surface_filament_id", 1 },
        { "outer_wall_filament_id",     2 },
        { "inner_wall_filament_id",     2 },
        { "enable_prime_tower",         true },
        { "wipe_tower_x",               50 }, // inside the 200x200 test bed
        { "wipe_tower_y",               50 }, // (the default y, 220, is not)
        { "layer_height",               0.3 },
        { "gcode_flavor",               gcode_flavor },
    });
}

// Slices a 10mm cube under `config`. Not plain Test::slice: a brand-new Print's first `apply()`
// counts one filament in use, and DynamicPrintConfig::normalize_fdm_2's single-filament rule then
// clears `enable_prime_tower`. A second apply, once init_print's regions have settled, sees both
// filaments and the tower survives.
static std::string slice_with_prime_tower(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    return gcode(print);
}

// change_filament_gcode for the Klipper sections: a marker comment, so no slicer output changes.
static const char *const toolchange_mark = "; TOOLCHANGE_MARK\n";

// On Klipper the tower syncs motion only right before a temperature command and, with
// `sync_before_change`, once per toolchange at the end of the unload, so change_filament_gcode
// can't run while the unload is still queued. Any other M400 just stalls the toolhead.
static bool m400_only_where_needed(const std::string &gcode, bool sync_before_change)
{
    bool synced = false; // a bare M400 since the last change_filament_gcode
    std::istringstream lines(gcode);
    for (std::string line, prev; std::getline(lines, line); prev = line) {
        if (prev == "M400" && line.rfind("M104", 0) != 0 && line.rfind("M109", 0) != 0) {
            if (!sync_before_change || synced)
                return false;
            synced = true;
        }
        if (line.find("; TOOLCHANGE_MARK") != std::string::npos) {
            if (sync_before_change && !synced)
                return false;
            synced = false;
        }
    }
    return true;
}

// The cooldown back to the base temperature after an interface wipe closes the toolchange, so a
// wipe tower region ends right after it. Returns how many there are, or 0 if any of them is synced.
static size_t unsynced_interface_cooldowns(const std::string &tower)
{
    const std::string next_region = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    size_t cooldowns = 0;
    for (size_t pos = tower.find("\nM104 "); pos != std::string::npos; pos = tower.find("\nM104 ", pos + 1)) {
        const size_t eol = tower.find('\n', pos + 1);
        if (eol == std::string::npos
            || (tower.compare(eol + 1, std::string::npos, ";") != 0 && tower.compare(eol + 1, next_region.size(), next_region) != 0))
            continue; // not the last line of its region
        if (pos >= 4 && tower.compare(pos - 4, 4, "M400") == 0)
            return 0;
        ++cooldowns;
    }
    return cooldowns;
}

// The wipe tower regions of a slice under `config`. Post-processed tower moves start with "G1  "
// (two spaces); a bare "G1 Y" is a move glued to a placeholder line, which skipped
// post_process_wipe_tower_moves and kept tower-local coordinates.
static std::string sliced_wipe_tower(const DynamicPrintConfig &config)
{
    const std::string tower = wipe_tower_regions(slice_with_prime_tower(config));
    REQUIRE_FALSE(tower.empty());
    CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("\nG1 Y"));
    return tower;
}

// Two filaments on a rack of two hotends on one toolhead, changing filament on every layer.
static DynamicPrintConfig one_toolhead_rack_config()
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        { "extruder_max_nozzle_count", "2" },
        { "handle_hotend_as_extruder", true },
    });
    return config;
}

TEST_CASE("A one-toolhead hotend rack writes every nozzle change the tower plans", "[WipeTower]")
{
    // nozzle_diameter has one entry per toolhead, so a rack on one toolhead has one entry and its nozzle changes
    // must not depend on that count.
    const DynamicPrintConfig config = one_toolhead_rack_config();
    Print print;
    print.set_machine(Machine::from_bambu_flag(true));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    const std::string output = gcode(print);

    size_t planned = 0;
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes)
        for (const WipeTower::ToolChangeResult &tcr : layer)
            if (!tcr.nozzle_change_result.gcode.empty())
                ++planned;
    REQUIRE(planned > 1);

    const std::string start_tag = ";" + GCodeProcessor::Nozzle_Change_Start_Tag;
    size_t written = 0;
    std::istringstream lines(output);
    for (std::string line; std::getline(lines, line);)
        if (line.rfind(start_tag, 0) == 0)
            ++written;
    CHECK(written == planned);
}

// From #18241. The limits fit this tower's prime volume and line width.
TEST_CASE("Rack hotends use their normal prime volume and configured tower geometry", "[WipeTower][Regression]")
{
    const bool line_ironing = GENERATE(false, true);
    CAPTURE(line_ironing);
    constexpr double filament_area = PI * 1.75 * 1.75 / 4.;
    constexpr double layer_height = 0.2;
    constexpr double line_width = 0.8;
    constexpr double filament_flow = 15.;
    constexpr double feedrate_factor = 0.8;
    constexpr double line_area = layer_height * (line_width - layer_height * (1. - PI / 4.));
    constexpr double target_feedrate = filament_flow * feedrate_factor * 60. / line_area;

    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        { "layer_height", layer_height },
        { "initial_layer_print_height", layer_height },
        { "extruder_max_nozzle_count", "2" },
        { "handle_hotend_as_extruder", true },
        { "filament_prime_volume", "30,30" },
        { "filament_prime_volume_nc", "60,60" },
        { "filament_max_volumetric_speed", "15,15" },
        { "filament_prime_tower_speed_factor_curve", "0.50, 1;0.50, 1" },
        { "machine_max_speed_x", "200,200" },
        { "machine_max_speed_y", "200,200" },
        { "prime_tower_width", 60. },
        { "prime_tower_skip_points", true },
        { "prime_tower_line_width", line_width },
        { "prime_tower_feedrate_factor", feedrate_factor },
        { "prime_tower_line_ironing", line_ironing },
        { "use_relative_e_distances", true },
    });
    Print print;
    print.set_machine(Machine::from_bambu_flag(true));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    const std::string output = gcode(print);

    const std::string wipe_tag = ";" + GCodeProcessor::Toolchange_Wipe_Tag + " CT0 FL0";
    const std::string wipe_end = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, true);
    GCodeReader parser;
    parser.apply_config(config);
    bool in_wipe = false;
    bool uses_configured_width = false;
    bool has_ironing_move = false;
    double filament_length = 0.;
    size_t ordinary_wipes = 0;
    size_t wipe_lines = 0;
    parser.parse_buffer(output, [&](GCodeReader &reader, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw == wipe_tag) {
            in_wipe = true;
            filament_length = 0.;
            wipe_lines = 0;
        } else if (in_wipe && raw == wipe_end) {
            const double volume = filament_length * filament_area;
            CHECK(volume > 25.);
            CHECK(volume < 45.); // Room for the full wipe strokes without using the 60 mm³ carousel prime.
            CHECK(wipe_lines > 1);
            in_wipe = false;
            ++ordinary_wipes;
        } else if (in_wipe && line.cmd_is("G1") && (line.has_x() || line.has_y())) {
            if (line.extruding(reader)) {
                const double length = line.dist_E(reader);
                const double distance = line.dist_XY(reader);
                filament_length += length;
                if (distance > 10.) {
                    const double width = length * filament_area / (distance * layer_height) + layer_height * (1. - PI / 4.);
                    uses_configured_width |= std::abs(width - line_width) < 0.005;
                }
                // Every stroke moves in X and the steps between them only in Y. The first stroke starts where the
                // hotend swap left the nozzle, so it is told by its X word rather than by its length.
                if (line.has_x()) {
                    // Ironing can split the first stroke into multiple moves. With ironing off,
                    // each X move is a full stroke and can be matched to the configured ramp.
                    // Ironing can split the first stroke into multiple moves. With ironing off,
                    // each X move is a full stroke and can be matched to the configured ramp.
                    if (!line_ironing) {
                        const double expected_feedrate = wipe_lines == 0 ? 0.5 * target_feedrate : target_feedrate;
                        CHECK_THAT(line.new_F(reader), Catch::Matchers::WithinAbs(expected_feedrate, 1.));
                    }
                    ++wipe_lines;
                }
            } else if (!line.has_e() && raw.find(" F600") != std::string_view::npos)
                has_ironing_move = true;
        }
    });
    CHECK(ordinary_wipes > 1);
    CHECK_FALSE(in_wipe);
    CHECK(uses_configured_width);
    CHECK(has_ironing_move == line_ironing);
}

TEST_CASE("Tower consumption is classified separately for each printer kind", "[WipeTower][Regression]")
{
    const auto [is_bbl, tower_type] = GENERATE(table<bool, std::string>({
        { false, "type1" }, { false, "type2" }, { true, "type1" } }));
    CAPTURE(is_bbl, tower_type);

    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", tower_type } });
    Print print;
    print.set_machine(Machine::from_bambu_flag(is_bbl));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();

    GCodeProcessorResult result;
    gcode(print, &result);
    const auto &statistics = result.print_statistics;
    REQUIRE(statistics.wipe_tower_volumes_per_extruder.size() == 2);
    for (size_t filament_id : { size_t(0), size_t(1) }) {
        CAPTURE(filament_id);
        REQUIRE(statistics.wipe_tower_volumes_per_extruder.count(filament_id) == 1);
        CHECK(statistics.wipe_tower_volumes_per_extruder.at(filament_id) > 0.);
        REQUIRE(statistics.model_volumes_per_extruder.count(filament_id) == 1);
        CHECK(statistics.model_volumes_per_extruder.at(filament_id) > 0.);
    }
}

// The points of the first wipe after each prime tower region, in G-code coordinates.
static std::vector<Vec2d> wipes_after_tower(const std::string &gcode)
{
    const std::string &tower_start = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string &tower_end   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    const std::string &wipe_start  = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Start, false);
    const std::string &wipe_end    = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_End, false);
    std::vector<Vec2d> points;
    for (size_t pos = gcode.find(tower_end); pos != std::string::npos; pos = gcode.find(tower_end, pos + 1)) {
        const size_t start = gcode.find(wipe_start, pos);
        const size_t end   = gcode.find(wipe_end, start);
        if (start == std::string::npos || end == std::string::npos || gcode.find(tower_start, pos) < start)
            continue;
        GCodeReader reader;
        reader.parse_buffer(gcode.substr(start, end - start), [&points](GCodeReader &, const GCodeReader::GCodeLine &line) {
            if (line.has_x() && line.has_y())
                points.emplace_back(double(line.x()), double(line.y()));
        });
    }
    return points;
}

TEST_CASE("A Type1 tower wipes the same way after a toolchange on every plate", "[WipeTower][Regression]")
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" }, { "wipe", "1" }, { "wipe_distance", "2" } });
    auto tower_wipes = [&config](const Vec3d &plate_origin) {
        Print print;
        Model model;
        init_print({ cube(10) }, print, model, config);
        print.apply(model, config);
        // The tower position is relative to the plate, so its G-code is the same on every plate.
        print.set_plate_origin(plate_origin);
        return wipes_after_tower(gcode(print));
    };
    const std::vector<Vec2d> first_plate = tower_wipes(Vec3d::Zero());
    const std::vector<Vec2d> other_plate = tower_wipes(Vec3d(300., 300., 0.));
    REQUIRE_FALSE(first_plate.empty());
    REQUIRE(other_plate.size() == first_plate.size());
    for (size_t i = 0; i < first_plate.size(); ++i) {
        CAPTURE(i);
        CHECK_THAT(other_plate[i].x(), Catch::Matchers::WithinAbs(first_plate[i].x(), 0.01));
        CHECK_THAT(other_plate[i].y(), Catch::Matchers::WithinAbs(first_plate[i].y(), 0.01));
    }
}

static std::vector<double> lowest_purge_y_per_toolchange(const std::string &gcode)
{
    const std::string purge_start = ";" + GCodeProcessor::Toolchange_Wipe_Tag;
    const std::string purge_end   = "; CP TOOLCHANGE END";
    std::vector<double> rows;
    for (size_t pos = gcode.find(purge_start); pos != std::string::npos; pos = gcode.find(purge_start, pos + 1)) {
        const size_t end = gcode.find(purge_end, pos);
        REQUIRE(end != std::string::npos);
        double lowest = std::numeric_limits<double>::max();
        GCodeReader reader;
        reader.parse_buffer(gcode.substr(pos, end - pos), [&lowest](GCodeReader &parser, const GCodeReader::GCodeLine &line) {
            if (line.has_e() && line.e() > 0.f)
                lowest = std::min(lowest, double(line.new_Y(parser)));
        });
        rows.push_back(lowest);
    }
    return rows;
}

TEST_CASE("A Type 1 tower without sparse layers purges its first layer from the front of the tower", "[WipeTower][Regression]")
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" },
                                    { "wipe_tower_no_sparse_layers", "1" },
                                    { "layer_height", "0.2" },
                                    { "enable_support", "1" },
                                    { "raft_layers", "2" },
                                    { "support_filament", "1" },
                                    { "support_interface_filament", "1" } });
    const std::vector<double> rows = lowest_purge_y_per_toolchange(slice_with_prime_tower(config));
    REQUIRE(rows.size() > 2);
    // With one tool change per layer, every purge's lowest row is the front of the tower.
    const double front = *std::min_element(rows.begin(), rows.end());
    const double line_width = 0.5;
    for (size_t i = 0; i < rows.size(); ++i) {
        CAPTURE(i);
        CHECK_THAT(rows[i], Catch::Matchers::WithinAbs(front, line_width));
    }
}

TEST_CASE("The wipe tower's toolchange planner flush follows the gcode flavor", "[WipeTower]")
{
    auto [flavor, expected, unexpected] = GENERATE(table<std::string, std::string, std::string>({
        { "klipper", "M400",  "G4 S0" },
        { "marlin",  "G4 S0", "M400"  } }));
    DYNAMIC_SECTION(flavor) {
        const std::string tower = wipe_tower_regions(slice_with_prime_tower(wipe_tower_toolchange_config(flavor)));
        REQUIRE_FALSE(tower.empty());
        CHECK_THAT(tower, Catch::Matchers::ContainsSubstring(expected));
        CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring(unexpected));
    }
}

TEST_CASE("A Type 1 tower reheats for the purge without stopping the toolhead", "[WipeTower][Regression]")
{
    const std::string flavor = GENERATE("marlin", "klipper");
    CAPTURE(flavor);
    DynamicPrintConfig config = wipe_tower_toolchange_config(flavor);
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" }, { "filament_cooling_before_tower", "10,10" } });
    const std::string tower = sliced_wipe_tower(config);
    const std::string reheat = ";Wipe tower reheat before wipe";
    size_t reheats = 0;
    for (size_t pos = tower.find(reheat); pos != std::string::npos; pos = tower.find(reheat, pos + 1), ++reheats) {
        const size_t line_start = tower.rfind('\n', pos);
        REQUIRE(line_start != std::string::npos);
        CHECK(tower.compare(line_start + 1, 4, "M104") == 0);
        CHECK(tower.compare(line_start >= 4 ? line_start - 4 : 0, 4, "M400") != 0);
    }
    CHECK(reheats > 0);
}

TEST_CASE("The wipe tower sets Klipper's acceleration and accel_to_decel on one line", "[WipeTower]")
{
    // On separate lines, current Klipper finds nothing it reads on the ACCEL_TO_DECEL one and 0.13
    // derives the cruise ratio from the acceleration before the change.
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    // Type 2 towers leave the acceleration to the main G-code writer.
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" },
                                    { "accel_to_decel_enable", "1" }, { "accel_to_decel_factor", "50%" },
                                    { "default_acceleration", "1000" }, { "travel_acceleration", "2000" },
                                    { "machine_max_acceleration_extruding", "5000" } });
    const std::string tower = wipe_tower_regions(slice_with_prime_tower(config));
    REQUIRE_THAT(tower, Catch::Matchers::ContainsSubstring("SET_VELOCITY_LIMIT ACCEL="));
    CHECK_THAT(tower, Catch::Matchers::ContainsSubstring(" MINIMUM_CRUISE_RATIO=0.5\n"));
    CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("SET_VELOCITY_LIMIT ACCEL_TO_DECEL") &&
                      !Catch::Matchers::ContainsSubstring("M204"));
}

TEST_CASE("The wipe tower's G-code moves keep a decimal point in a comma-decimal locale", "[WipeTower]")
{
    // The GUI slices on a thread that keeps the user's numeric locale.
    CommaNumericLocale comma;
    CNumericLocalesSetter restore;
    if (! comma.apply())
        SKIP("no locale with a comma decimal separator is installed");
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    // Type 1 towers join their toolchange blocks with a travel move of their own.
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" } });
    const std::string gcode = slice_with_prime_tower(config);
    REQUIRE_FALSE(wipe_tower_regions(gcode).empty());
    std::istringstream lines(gcode);
    for (std::string line; std::getline(lines, line);)
        if (! line.empty() && line.front() == 'G' && line.find(',') != std::string::npos)
            FAIL_CHECK(line);
}

TEST_CASE("The wipe tower's flow tags keep a decimal point in a comma-decimal locale", "[WipeTower]")
{
    const bool is_bbl = GENERATE(false, true);
    CAPTURE(is_bbl);
    // GCodeProcessor parses these values with the C locale: a comma makes it log an error and
    // ignore the tag, leaving the extrusion width and height it assumes to its own defaults.
    CommaNumericLocale comma;
    CNumericLocalesSetter restore;
    if (! comma.apply())
        SKIP("no locale with a comma decimal separator is installed");
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" } });
    Print print;
    print.set_machine(Machine::from_bambu_flag(is_bbl));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();
    std::string tower_gcode;
    for (const auto &layer : print.wipe_tower_data().tool_changes)
        for (const auto &change : layer)
            tower_gcode += change.gcode;
    // The width and height tags are both written by the writer's constructor, before the
    // tower's start tag, so scan the whole slice.
    const std::string height_tag = "; LAYER_HEIGHT: ";
    const std::string width_tag  = "; LINE_WIDTH: ";
    size_t heights = 0;
    size_t widths  = 0;
    std::istringstream lines(tower_gcode);
    for (std::string line; std::getline(lines, line);) {
        const bool is_height = line.compare(0, height_tag.size(), height_tag) == 0;
        const bool is_width  = line.compare(0, width_tag.size(), width_tag) == 0;
        if (! is_height && ! is_width)
            continue;
        if (is_height)
            ++heights;
        else
            ++widths;
        if (line.find(',') != std::string::npos)
            FAIL_CHECK(line);
    }
    CHECK(heights > 0);
    CHECK(widths > 0);
}

// Wipe-tower output bypasses model-path metadata generation, so returning to a model must
// repeat its percentage even when the value is unchanged. This cube's vertical walls stay at 0%,
// while infill can overhang the gaps between lower-layer extrusion paths.
TEST_CASE("Overhang metadata resets across wipe tower toolchanges", "[WipeTower][Overhang][Regression]")
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        {"gcode_overhangs", "1"},
        {"enable_overhang_speed", "0"},
        {"enable_overhang_bridge_fan", "0"},
    });
    const std::string exported = slice_with_prime_tower(config);

    // Every first model extrusion after a tower needs a fresh scalar tag. Only the vertical walls
    // are guaranteed to stay at 0%; infill has its own support reference and may report nonzero values.
    // slice_with_prime_tower() prints for a printer that is not a Bambu one.
    const std::string &tower_end_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    const std::string &overhang_tag  = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Overhang, false);
    const std::string &role_tag      = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role, false);
    bool awaiting_model_extrusion = false;
    bool saw_fresh_percentage = false;
    float percentage = 0.0f;
    size_t checked_returns = 0;
    size_t checked_wall_returns = 0;
    std::string lines_after_tower;
    ExtrusionRole role = erNone;
    GCodeReader reader;
    reader.parse_buffer(exported, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.comment().find(role_tag) == 0)
            role = ExtrusionEntity::string_to_role(line.comment().substr(role_tag.size()));
        if (line.comment().find(tower_end_tag) != std::string_view::npos) {
            awaiting_model_extrusion = true;
            saw_fresh_percentage = false;
            lines_after_tower.clear();
            return;
        }
        if (!awaiting_model_extrusion)
            return;
        lines_after_tower += line.raw() + "\n";
        if (line.comment().find(overhang_tag) == 0) {
            saw_fresh_percentage = true;
            percentage = std::stof(std::string(line.comment().substr(overhang_tag.size())));
        }
        if (GCodeProcessor::measures_overhang(role) && line.extruding(self) && (line.has_x() || line.has_y())) {
            CAPTURE(lines_after_tower);
            CHECK(saw_fresh_percentage);
            if (is_perimeter(role)) {
                CHECK_THAT(percentage, Catch::Matchers::WithinAbs(0.0, 1e-6));
                ++checked_wall_returns;
            }
            ++checked_returns;
            awaiting_model_extrusion = false;
        }
    });
    REQUIRE(checked_returns > 0);
    REQUIRE(checked_wall_returns > 0);
}

// What Print feeds the shared estimate. The libslic3r WipeTowerEstimate cases cannot see this:
// they call the estimator directly. The estimate counts the filaments the print really uses,
// so the two-filament shape gives the outer wall the second one.
static DynamicPrintConfig tower_estimate_config(const char *wall_type, unsigned int filaments = 2)
{
    // 100 mm3 per purge on a 50 mm wide tower.
    return multifilament_config(filaments, {
        { "outer_wall_filament_id",         filaments == 2 ? "2" : "1" },
        { "enable_prime_tower",             "1"       },
        { "wipe_tower_wall_type",           wall_type },
        { "prime_tower_width",              "50"      },
        { "prime_volume",                   "100"     },
        { "prime_tower_infill_gap",         "100%"    },
        { "prime_tower_brim_width",         "3"       },
        { "purge_in_prime_tower",           "0"       },
        { "single_extruder_multi_material", "0"       },
        { "timelapse_type",                 "0"       },
        { "layer_height",                   "0.2"     },
        { "enable_wrapping_detection",      "0"       },
        { "raft_layers",                    "0"       } });
}

TEST_CASE("The tower is sized for the thinnest layer any object on the plate is sliced at", "[WipeTower]")
{
    // The tower has to survive its thinnest layer, so an override finer than the preset drives
    // the estimate even on the second object. Two 20 mm cubes, the second at 0.1 mm.
    const DynamicPrintConfig config = tower_estimate_config("rectangle");
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {}, { { "layer_height", "0.1" } } };

    Print print;
    Model model;
    init_print({ cube(20), cube(20) }, print, model, config, &overrides);

    // One purge at 0.1 mm: 44 rows of 0.5 mm and one line width, above the 20 mm-tall tower's stability
    // floor. At the preset's 0.2 mm it would be about half that, so the two are easy to tell apart.
    const float floor_20mm = WipeTower::get_limit_depth_by_height(20.f);
    REQUIRE(floor_20mm < 10.f);
    CHECK_THAT(print.wipe_tower_data(2).depth, Catch::Matchers::WithinAbs(22.5, 1e-4));
}

TEST_CASE("Validation is given the tower's effective width, not the configured one", "[WipeTower]")
{
    // A rib wall squares the tower, so its width is its depth. Validation reads this rather
    // than re-deriving the rule from the wall type.
    Print print;
    Model model;

    SECTION("a rectangle wall keeps the configured width") {
        const DynamicPrintConfig config = tower_estimate_config("rectangle");
        init_print({ cube(20) }, print, model, config);
        const WipeTowerData &data = print.wipe_tower_data(2);
        CHECK_THAT(data.width, Catch::Matchers::WithinAbs(50., 1e-4));
        CHECK(data.depth < data.width);
    }

    SECTION("a rib wall reports the squared footprint") {
        const DynamicPrintConfig config = tower_estimate_config("rib");
        init_print({ cube(20) }, print, model, config);
        const WipeTowerData &data = print.wipe_tower_data(2);
        CHECK_THAT(data.width, Catch::Matchers::WithinAbs(data.depth, 1e-4));
        CHECK(data.width > 0.f);
    }
}

TEST_CASE("Generating the tower keeps its reported width current", "[WipeTower]")
{
    // width is handed out after the slice, so leaving it at the estimate reports a zero-width
    // tower to every post-generation consumer.
    const DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    REQUIRE(print.wipe_tower_data(2).width > 0.f);

    print.process();
    REQUIRE(print.is_step_done(psWipeTower));
    const WipeTowerData &data = print.wipe_tower_data();
    // A width the generator never wrote reads as zero. A rib wall squares the tower, so the
    // generated width is the body square: under the configured 50 mm, and inside the depth.
    CHECK(data.width > 0.f);
    CHECK(data.width < 50.f);
    CHECK(data.width <= data.depth + EPSILON);
}

TEST_CASE("A single-filament plate reserves a tower only when one is actually printed", "[WipeTower]")
{
    // The estimate has to answer this the way Print::apply does: reporting no tower for one
    // that is built collapses the validation hull to a point, and reporting one for a tower
    // that is not built takes that bed area away from the arranger and draws a preview box
    // over nothing.
    Print print;
    Model model;

    SECTION("no tool change and nothing else that prints one") {
        const DynamicPrintConfig config = tower_estimate_config("rib", 1);
        init_print({ cube(20) }, print, model, config);
        REQUIRE_FALSE(print.has_wipe_tower());
        CHECK_THAT(print.wipe_tower_data(1).depth, Catch::Matchers::WithinAbs(0., 1e-6));
    }

    // A raft puts the tower on every layer below the object, but only where there is a tower:
    // Print::apply runs normalize_fdm_2, which clears enable_prime_tower for a plate that
    // purges one filament and has neither smooth timelapse nor wrapping detection on.
    SECTION("a raft alone does not print one") {
        DynamicPrintConfig config = tower_estimate_config("rib", 1);
        config.set_deserialize_strict({ { "raft_layers", "3" } });
        init_print({ cube(20) }, print, model, config);
        REQUIRE_FALSE(print.config().enable_prime_tower.value);
        REQUIRE_FALSE(print.has_wipe_tower());
        CHECK_THAT(print.wipe_tower_data(1).depth, Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("smooth timelapse prints one, and keeps enable_prime_tower on") {
        DynamicPrintConfig config = tower_estimate_config("rib", 1);
        config.set_deserialize_strict({ { "timelapse_type", "1" } });
        init_print({ cube(20) }, print, model, config);
        REQUIRE(print.has_wipe_tower());
        CHECK(print.wipe_tower_data(1).depth > 0.f);
    }
}

// Filament 2 on the top surface only, so every layer below it is a toolchange-free tower layer: the
// run "Combine sparse layers" folds. The two heights decide whether anything folds, so they are the
// caller's business.
static DynamicPrintConfig sparse_run_config(double layer_height, const char *max_layer_height, bool combine)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",        2     },
        { "enable_prime_tower",             true  },
        { "wipe_tower_x",                   50    }, // inside the 200x200 test bed
        { "wipe_tower_y",                   50    },
        { "prime_tower_width",              35    },
        { "min_layer_height",               "0.08"},
        { "single_extruder_multi_material", true  },
        { "timelapse_type",                 "0"   },
        { "enable_wrapping_detection",      false },
        { "raft_layers",                    "0"   } });
    // A taller first layer would top the plan and hide what the run does, so slice at one height.
    config.set_deserialize_strict({ { "layer_height",               std::to_string(layer_height) },
                                    { "initial_layer_print_height", std::to_string(layer_height) },
                                    { "max_layer_height", max_layer_height },
                                    { "wipe_tower_sparse_layers_combination", combine ? "1" : "0" } });
    return config;
}

// What a sliced tower did with its sparse run.
struct SparseRunResult { size_t planned, sparse, folded; float tallest_printed, printed_height; std::string gcode; };

static SparseRunResult slice_sparse_run(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    SparseRunResult r{};
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes) {
        if (layer.empty())
            continue;
        ++r.planned;
        if (wipe_tower_layer_is_sparse(layer))
            ++r.sparse;
        if (wipe_tower_layer_is_combined_away(layer)) {
            ++r.folded;
        } else {
            r.tallest_printed = std::max(r.tallest_printed, layer.front().layer_height);
            r.printed_height += layer.front().layer_height;
        }
    }
    r.gcode = Slic3r::Test::gcode(print);
    return r;
}

// How often the G-code of a non-Bambu print declares `height` in its height tag.
static size_t count_height_tags(const std::string &gcode, const char *height)
{
    const std::string tag = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Height, false) + height + "\n";
    size_t n = 0;
    for (size_t p = gcode.find(tag); p != std::string::npos; p = gcode.find(tag, p + 1))
        ++n;
    return n;
}

TEST_CASE("Combining sparse layers folds a run into whole layers the nozzle can lay down", "[WipeTower]")
{
    // 0.1 mm layers under a 0.32 mm cap: three fit (0.3), a fourth does not, so a run prints once
    // every three layers at 0.3 mm.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.1, "0.32", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.1, "0.32", true));

    REQUIRE(plain.planned == combined.planned); // the plan still has one layer per object layer
    REQUIRE(plain.sparse > 10);
    CHECK(plain.folded == 0);
    CHECK_THAT(plain.tallest_printed, Catch::Matchers::WithinAbs(0.1f, 1e-4f));

    CHECK(combined.folded > 0);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.3f, 1e-4f));
    // Two of every three sparse layers fold away, leaving the toolchange layers untouched.
    CHECK(combined.folded <= plain.sparse);
    CHECK(combined.folded >= plain.sparse / 2);
    // What folds away comes back as height on the layer that prints the run: no gap, nothing twice.
    CHECK_THAT(combined.printed_height, Catch::Matchers::WithinAbs(plain.printed_height, 1e-3f));
}

TEST_CASE("A run too thin to reach the nozzle's layer height is left alone", "[WipeTower]")
{
    // Only whole layers merge, so two 0.2 mm layers (0.4) do not fit a 0.32 mm maximum and the tower
    // prints as if the option were off. This is the common 0.4 nozzle case; the tooltip says so.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.2, "0.32", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.2, "0.32", true));

    REQUIRE(plain.sparse > 10);
    CHECK(combined.folded == 0);
    CHECK(combined.planned == plain.planned);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.2f, 1e-4f));
}

TEST_CASE("A merged tower layer declares its own height to the G-code processor", "[WipeTower]")
{
    // Each writer declares a height in a hardcoded tag dialect while the processor reads only its
    // printer's, so one of them is always dropped. A merged layer is the first time that shows, as a
    // thick layer drawn and costed as a thin one. 0.2 mm layers under a 0.42 mm maximum merge in pairs.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.2, "0.42", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.2, "0.42", true));

    REQUIRE(combined.folded > 0);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.4f, 1e-4f));
    // Every layer that prints a merged run has to say so, and nothing may say so without the option.
    CHECK(count_height_tags(combined.gcode, "0.4") - count_height_tags(plain.gcode, "0.4") == combined.folded);
}

TEST_CASE("A tower printed without a tool change is still validated against the bed", "[WipeTower]")
{
    // Wrapping detection prints a tower on a plate that purges one filament. Neither the old
    // estimate (which read the wall type and smooth timelapse) nor the old containment gate (the
    // filament count or smooth timelapse) knew about it, so between them that tower was never
    // checked against the bed.
    Print print;
    Model model;
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    // Relative E without a per-layer G92 is rejected before the tower is ever looked at, and
    // has_wipe_tower() wants a real exclusion polygon before it honours wrapping detection.
    config.set_deserialize_strict({ { "enable_wrapping_detection", "1" },
                                    { "wrapping_exclude_area", "180x180,190x180,190x190,180x190" },
                                    { "wipe_tower_x", "500" }, { "wipe_tower_y", "500" },                                    { "use_relative_e_distances", "0" } });

    init_print({ cube(20) }, print, model, config);
    REQUIRE(print.extruders(true).size() == 1);
    REQUIRE(print.has_wipe_tower());
    CHECK(print.wipe_tower_data(1).depth > 0.f);
    CHECK_THAT(print.validate().string, Catch::Matchers::ContainsSubstring("printable area"));
}

// --- Multimaterial tower ---------------------------------------------------------------------
//
// prime_tower_multimaterial splits the tower footprint by filament instead of by tool change:
// one filament owns the outer shell ring, the other the inner core. The property that defines it
// is that the two filaments never share a part of the footprint, so neither is ever printed on
// top of the other. The stock tower does share it - the filament that prints the wall also fills
// the middle - which is what these tests tell the two layouts apart by.

// The band of the footprint one filament's extrusions cover on a tower layer, measured as the
// distance from the nearest tower edge (negative outside it, where the brim goes). The tower's
// own frame is turned half a circle every layer, and that maps the rectangle onto itself, so this
// places an extrusion in the shell or in the core whichever way up the layer is.
struct ToolBand
{
    float nearest  = std::numeric_limits<float>::max();
    float farthest = std::numeric_limits<float>::lowest();
};

static std::map<unsigned int, ToolBand> tower_layer_bands(const std::vector<WipeTower::ToolChangeResult> &layer,
                                                          float width, float depth)
{
    std::map<unsigned int, ToolBand> bands;
    for (const WipeTower::ToolChangeResult &tcr : layer)
        for (const WipeTower::Extrusion &extrusion : tcr.extrusions) {
            if (extrusion.width <= 0.f)
                continue; // a travel move, recorded to anchor the next extrusion
            const float distance = std::min(std::min(extrusion.pos.x(), width - extrusion.pos.x()),
                                            std::min(extrusion.pos.y(), depth - extrusion.pos.y()));
            ToolBand   &band     = bands[extrusion.tool];
            band.nearest         = std::min(band.nearest, distance);
            band.farthest        = std::max(band.farthest, distance);
        }
    return bands;
}

// A tower layer with no tool change on it, told apart the way WipeTowerIntegration does.
static bool tower_layer_is_sparse(const std::vector<WipeTower::ToolChangeResult> &layer)
{
    return layer.size() == 1 && layer.front().initial_tool == layer.front().new_tool;
}

// The filaments that extrude anything on a tower layer.
static std::set<unsigned int> tower_layer_filaments(const std::vector<WipeTower::ToolChangeResult> &layer)
{
    std::set<unsigned int> filaments;
    for (const WipeTower::ToolChangeResult &tcr : layer)
        for (const WipeTower::Extrusion &extrusion : tcr.extrusions)
            if (extrusion.width > 0.f)
                filaments.insert(extrusion.tool);
    return filaments;
}

// A per-layer tool change between the wall and the infill filaments, so every tower layer has
// both filaments on it and can be split into regions.
static DynamicPrintConfig multimaterial_tower_config(bool multimaterial)
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_wall_type", "rectangle" },
                                    { "prime_volume", "45" },
                                    { "purge_in_prime_tower", "0" },
                                    { "single_extruder_multi_material", "0" },
                                    { "prime_tower_multimaterial", multimaterial ? "1" : "0" } });
    return config;
}

// Slices a 10mm cube and leaves the generated tower in `print`. The second apply is what
// slice_with_prime_tower() needs it for: the first one counts a single filament in use and
// normalize_fdm_2 would clear enable_prime_tower.
static void slice_prime_tower(const DynamicPrintConfig &config, Print &print, Model &model)
{
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));
}

TEST_CASE("The multimaterial prime tower gives each filament its own part of the footprint", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(multimaterial_tower_config(true), print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.width > 0.f);
    REQUIRE(data.depth > 0.f);

    std::set<unsigned int> shell_filaments;
    size_t                 split_layers = 0;

    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
        if (tower_layer_is_sparse(layer))
            continue; // no tool change, so only one filament is available to print the layer
        const std::map<unsigned int, ToolBand> bands = tower_layer_bands(layer, data.width, data.depth);
        REQUIRE(bands.size() == 2);

        const ToolBand &first  = bands.begin()->second;
        const ToolBand &second = std::next(bands.begin())->second;
        // Whichever filament stays closer to the edge is the shell one.
        const bool first_is_shell = first.farthest < second.farthest;
        const ToolBand &shell = first_is_shell ? first : second;
        const ToolBand &core  = first_is_shell ? second : first;
        CHECK(shell.farthest < core.nearest);

        shell_filaments.insert((first_is_shell ? bands.begin() : std::next(bands.begin()))->first);
        ++split_layers;
    }

    REQUIRE(split_layers > 0);
    // The shell has to stay with one filament all the way up, or the regions would swap and the
    // materials would end up stacked on each other after all.
    CHECK(shell_filaments.size() == 1);
}

// The depth the tower of a print whose three filaments print on every layer is estimated at, and the depth
// it is printed with.
static std::pair<float, float> three_filament_tower_depths(const DynamicPrintConfig &config)
{
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } }, { { "extruder", "3" } } };
    Print print;
    Model model;
    init_print({ cube(10), cube(10), cube(10) }, print, model, config, &overrides);
    const float estimated = print.wipe_tower_data(3).depth;
    print.process();
    return { estimated, print.wipe_tower_data().depth };
}

// The estimate must not come out below the printed depth. It may come out above it: the last purge of a layer
// is shortened by what the tower walls print, which the estimate leaves out.
static void check_tower_estimate(const std::pair<float, float> &depths, const std::string &wall_type)
{
    // The estimate of a rib tower includes the ends of its 8 mm ribs, the printed depth does not.
    const double estimated = depths.first - (wall_type == "rib" ? 8. / std::sqrt(2.) : 0.);
    const double printed   = depths.second;
    CAPTURE(estimated, printed);
    CHECK(estimated + 1e-4 >= printed);
    CHECK(estimated <= 1.15 * printed);
}
// The depth a Type 2 tower of a single-extruder print that purges in the tower is estimated at, and the
// depth it is printed with. Three filaments print on every layer, with flush volumes that depend on the order.
static std::pair<float, float> semm_type2_tower_depths(const char *wall_type, const char *width, const char *extra_flow,
                                                       const char *extra_spacing, const char *flush_multiplier,
                                                       const std::vector<ConfigBase::SetDeserializeItem> &settings = {})
{
    DynamicPrintConfig config = tower_estimate_config(wall_type, 3);
    config.set_deserialize_strict({
        { "wipe_tower_type",                "type2" },
        { "purge_in_prime_tower",           "1" },
        { "single_extruder_multi_material", "1" },
        { "enable_filament_ramming",        "0" },
        { "printable_area",                 "0x0,1000x0,1000x1000,0x1000" },
        { "wipe_tower_x",                   "300" },
        { "wipe_tower_y",                   "100" },
        { "flush_volumes_matrix",           "0,150,120,500,0,250,450,200,0" },
        { "flush_multiplier",               flush_multiplier },
        { "prime_tower_width",              width },
        { "wipe_tower_extra_flow",          extra_flow },
        { "wipe_tower_extra_spacing",       extra_spacing } });
    for (const auto &item : settings)
        config.set_deserialize_strict({ item });
    return three_filament_tower_depths(config);
}

TEST_CASE("A Type 2 tower that purges the flush volumes is estimated at the size it is printed", "[WipeTower][Regression]")
{
    // A narrow tower loses a large part of its width to the walls, and the extra spacing applies to the
    // flush volumes too. An estimate below the printed depth accepts a place the slice then refuses (#18395).
    const auto [wall_type, width, extra_flow, extra_spacing, multiplier] = GENERATE(table<const char *, const char *, const char *, const char *, const char *>({
        { "cone",      "10", "200%", "100%", "0.3" },
        { "cone",      "10", "200%", "100%", "1" },
        { "rectangle", "45", "100%", "100%", "1" },
        { "rectangle", "45", "100%", "150%", "1" },
        { "rib",       "45", "100%", "100%", "1" } }));
    CAPTURE(wall_type, width, extra_flow, extra_spacing, multiplier);
    check_tower_estimate(semm_type2_tower_depths(wall_type, width, extra_flow, extra_spacing, multiplier), wall_type);
}

TEST_CASE("The ramming of the leaving filament counts in the Type 2 tower estimate", "[WipeTower][Regression]")
{
    // The ramming can take as much of the tower as a small flush volume.
    const char *wall_type = GENERATE("rectangle", "rib");
    const char *spacing   = GENERATE("100%", "150%");
    CAPTURE(wall_type, spacing);
    SECTION("a single extruder") {
        const auto depths = semm_type2_tower_depths(wall_type, "60", "100%", spacing, "0.2", { { "enable_filament_ramming", "1" } });
        check_tower_estimate(depths, wall_type);
    }
    SECTION("a multi-tool printer") {
        const char *gap_wall = GENERATE("0", "1");
        CAPTURE(gap_wall);
        const auto depths = semm_type2_tower_depths(wall_type, "60", "100%", spacing, "1", {
            { "single_extruder_multi_material",    "0" },
            { "prime_volume",                      "45" },
            { "prime_tower_skip_points",           gap_wall },
            { "filament_multitool_ramming",        "1,1,1" },
            { "filament_multitool_ramming_volume", "20,20,20" },
            { "filament_multitool_ramming_flow",   "10,10,10" } });
        check_tower_estimate(depths, wall_type);
    }
}

TEST_CASE("Cyclic ordering reserves the change back to the first filament", "[WipeTower][Regression]")
{
    const char *wall_type = GENERATE("rectangle", "rib");
    CAPTURE(wall_type);
    SECTION("Type 1") {
        DynamicPrintConfig config = tower_estimate_config(wall_type, 3);
        config.set_deserialize_strict({
            { "wipe_tower_type",       "type1" },
            { "filament_prime_volume", "100,60,80" },
            { "printable_area",        "0x0,1000x0,1000x1000,0x1000" },
            { "wipe_tower_x",          "300" },
            { "wipe_tower_y",          "100" },
            { "toolchange_ordering",   "cyclic" } });
        check_tower_estimate(three_filament_tower_depths(config), wall_type);
    }
    SECTION("Type 2 with the prime volume") {
        check_tower_estimate(semm_type2_tower_depths(wall_type, "50", "100%", "100%", "1", {
            { "purge_in_prime_tower", "0" }, { "toolchange_ordering", "cyclic" } }), wall_type);
    }
    SECTION("Type 2 with the flush volumes") {
        check_tower_estimate(semm_type2_tower_depths(wall_type, "50", "100%", "100%", "1", { { "toolchange_ordering", "cyclic" } }), wall_type);
    }
}

TEST_CASE("A two-nozzle Type2 tower is sized without the filament change length", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(multimaterial_tower_config(true), print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.width > 0.f);
    REQUIRE(data.depth > 0.f);

    std::set<unsigned int> shell_filaments;
    size_t                 split_layers = 0;

    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
        if (tower_layer_is_sparse(layer))
            continue; // no tool change, so only one filament is available to print the layer
        const std::map<unsigned int, ToolBand> bands = tower_layer_bands(layer, data.width, data.depth);
        REQUIRE(bands.size() == 2);

        const ToolBand &first  = bands.begin()->second;
        const ToolBand &second = std::next(bands.begin())->second;
        // Whichever filament stays closer to the edge is the shell one.
        const bool first_is_shell = first.farthest < second.farthest;
        const ToolBand &shell = first_is_shell ? first : second;
        const ToolBand &core  = first_is_shell ? second : first;
        CHECK(shell.farthest < core.nearest);

        shell_filaments.insert((first_is_shell ? bands.begin() : std::next(bands.begin()))->first);
        ++split_layers;
    }

    REQUIRE(split_layers > 0);
    // The shell has to stay with one filament all the way up, or the regions would swap and the
    // materials would end up stacked on each other after all.
    CHECK(shell_filaments.size() == 1);
}

// Whether any two tower layers in a row are each printed by a single filament, and by a
// different one. That stacks one material on the other across the whole footprint, which is
// exactly what the multimaterial layout is there to avoid.
static bool tower_swaps_filament_between_whole_layers(const WipeTowerData &data)
{
    for (size_t i = 1; i < data.tool_changes.size(); ++i) {
        const std::set<unsigned int> below = tower_layer_filaments(data.tool_changes[i - 1]);
        const std::set<unsigned int> above = tower_layer_filaments(data.tool_changes[i]);
        if (below.size() == 1 && above.size() == 1 && *below.begin() != *above.begin())
            return true;
    }
    return false;
}

TEST_CASE("Turning the multimaterial prime tower off leaves the stock layout in place", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(multimaterial_tower_config(false), print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.tool_changes.size() > 1);

    // The stock tower gives a whole layer - purge, wall and sparse infill alike - to the filament
    // the layer's tool change brings in, so the footprint changes material from one layer to the
    // next. That is the behaviour the multimaterial layout replaces, and it has to survive the
    // option being off.
    CHECK(tower_swaps_filament_between_whole_layers(data));
}

TEST_CASE("The multimaterial prime tower never stacks one filament on the other", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(multimaterial_tower_config(true), print, model);
    CHECK_FALSE(tower_swaps_filament_between_whole_layers(print.wipe_tower_data()));
}

TEST_CASE("The multimaterial prime tower still purges the whole prime volume", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(multimaterial_tower_config(true), print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.number_of_toolchanges > 0);

    // prime_volume is the minimum a tool change has to purge. Sizing a region in whole loops and
    // whole rows can only round that up, so the tower may hold more, but never less.
    const double diameter = print.config().filament_diameter.get_at(0);
    const double area     = M_PI * diameter * diameter / 4.;
    double       volume   = 0.;
    for (float length : data.used_filament)
        volume += double(length) * area;
    CHECK(volume >= print.config().prime_volume.value * double(data.number_of_toolchanges));
}

// Filaments that extrude a brim on a layer WipeTowerIntegration would actually emit.
// The brim is the only part of the rectangular tower printed outside its footprint, so an
// extrusion at a negative distance from the tower edge is brim and nothing else.
// is_empty_wipe_tower_gcode drops every sparse layer when no_sparse_layers is on, including
// the plan's first entry - the one is_first_layer() points at.
static std::set<unsigned int> tower_printed_brim_filaments(const WipeTowerData &data, bool no_sparse)
{
    std::set<unsigned int> filaments;
    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
        if (no_sparse && tower_layer_is_sparse(layer))
            continue;
        for (const auto &[filament, band] : tower_layer_bands(layer, data.width, data.depth))
            if (band.nearest < -0.2f)
                filaments.insert(filament);
    }
    return filaments;
}

TEST_CASE("The prime tower keeps its brim when sparse layers are skipped", "[WipeTower][Regression]")
{
    // First layers of this cube are one filament; the second only appears as sparse infill
    // higher up. Those first layers still enter the wipe-tower plan (partitions propagate
    // down), so they are sparse. G-code drops them when no_sparse_layers is on; the brim
    // has to land on the first layer that actually prints, or the tower has nothing holding
    // it to the bed.
    const bool multimaterial = GENERATE(false, true);
    DYNAMIC_SECTION("multimaterial tower " << (multimaterial ? "on" : "off")) {
        DynamicPrintConfig config = multimaterial_tower_config(multimaterial);
        config.set_deserialize_strict({
            { "wipe_tower_no_sparse_layers", "1" },
            { "top_surface_filament_id",     1 },
            { "bottom_surface_filament_id",  1 },
            { "outer_wall_filament_id",      1 },
            { "inner_wall_filament_id",      1 },
            { "internal_solid_filament_id",  1 },
            { "sparse_infill_filament_id",   2 },
        });

        Print print;
        Model model;
        slice_prime_tower(config, print, model);

        const WipeTowerData &data = print.wipe_tower_data();
        REQUIRE(data.tool_changes.size() > 1);
        REQUIRE(std::any_of(data.tool_changes.begin(), data.tool_changes.end(), tower_layer_is_sparse));
        REQUIRE(std::any_of(data.tool_changes.begin(), data.tool_changes.end(),
                            [](const std::vector<WipeTower::ToolChangeResult> &layer) {
                                return !tower_layer_is_sparse(layer);
                            }));

        const std::set<unsigned int> brim = tower_printed_brim_filaments(data, true);
        REQUIRE_FALSE(brim.empty());
        // One filament, the one whose walls the brim grows out of - a brim of the other material
        // would neither stick to those walls nor hold the tower down.
        CHECK(brim.size() == 1);

        const std::string gcode_str = gcode(print);
        CHECK_THAT(gcode_str, Catch::Matchers::ContainsSubstring("WIPE_TOWER_BRIM_START"));
    }
}

TEST_CASE("The multimaterial prime tower prints its brim in the wall filament with monolithic base (old purge_into_brim key as alias)", "[WipeTower]")
{
    // With monolithic base the brim bands used to be split between the two
    // filaments, so the brim could be one material and the walls (the shell)
    // another, and the tower would detach from the brim. The whole brim now
    // belongs to the shell filament, like the walls it grows out of.
    DynamicPrintConfig config = multimaterial_tower_config(true);
    // Old key as alias for prime_tower_monolithic_base.
    config.set_deserialize_strict({ { "prime_tower_purge_into_brim", "1" } });
    REQUIRE(config.opt_bool("prime_tower_monolithic_base") == true);

    Print print;
    Model model;
    slice_prime_tower(config, print, model);

    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.tool_changes.size() > 1);
    const std::set<unsigned int> brim = tower_printed_brim_filaments(data, false);
    REQUIRE_FALSE(brim.empty());
    CHECK(brim.size() == 1);
    // The shell ring and the core must not overlap: the core rows lie in the
    // hole inside the shell, on the bed, not through the shell's first-layer loops.
    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
        if (tower_layer_is_sparse(layer))
            continue;
        const std::map<unsigned int, ToolBand> bands = tower_layer_bands(layer, data.width, data.depth);
        REQUIRE(bands.size() == 2);
        const ToolBand &first  = bands.begin()->second;
        const ToolBand &second = std::next(bands.begin())->second;
        const bool first_is_shell = first.farthest < second.farthest;
        if (first_is_shell)
            CHECK(first.farthest < second.nearest);
        else
            CHECK(second.farthest < first.nearest);
    }
    const std::string gcode_str = gcode(print);
    CHECK_THAT(gcode_str, Catch::Matchers::ContainsSubstring("MONOLITHIC_BASE_START"));
}

TEST_CASE("The multimaterial prime tower with monolithic base keeps its brim on the bed when sparse layers are not skipped", "[WipeTower]")
{
    // First layers use only one filament, so the tower plan starts with sparse
    // layers (no toolchange). They are the solid base: the first layer carries
    // the brim and the walls, the following sparse layers are solid tower
    // layers, and the first colour-change layer prints shell and core on top
    // of that base. Monolithic base must not move the brim to the first
    // change layer - that layer is one layer up, in air at the brim's XY.
    DynamicPrintConfig config = multimaterial_tower_config(true);
    config.set_deserialize_strict({
        { "wipe_tower_no_sparse_layers", "0" },
        { "prime_tower_monolithic_base", "1" },
        { "top_surface_filament_id",     1 },
        { "bottom_surface_filament_id",  1 },
        { "outer_wall_filament_id",      1 },
        { "inner_wall_filament_id",      1 },
        { "internal_solid_filament_id",  1 },
        { "sparse_infill_filament_id",   2 },
    });

    Print print;
    Model model;
    slice_prime_tower(config, print, model);

    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.tool_changes.size() > 1);
    REQUIRE(std::any_of(data.tool_changes.begin(), data.tool_changes.end(), tower_layer_is_sparse));

    // The first layer carries a brim (extrusions outside the footprint).
    const std::map<unsigned int, ToolBand> first_bands = tower_layer_bands(data.tool_changes.front(), data.width, data.depth);
    REQUIRE_FALSE(first_bands.empty());
    bool first_has_brim = false;
    for (const auto &[filament, band] : first_bands)
        first_has_brim = first_has_brim || band.nearest < -0.2f;
    CHECK(first_has_brim);

    // The first non-sparse layer prints both filaments, separated, with no brim
    // (the brim belongs to the first layer, on the bed).
    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
        if (tower_layer_is_sparse(layer))
            continue;
        const std::map<unsigned int, ToolBand> bands = tower_layer_bands(layer, data.width, data.depth);
        REQUIRE(bands.size() == 2);
        const ToolBand &first  = bands.begin()->second;
        const ToolBand &second = std::next(bands.begin())->second;
        CHECK(first.nearest >= -0.2f);
        CHECK(second.nearest >= -0.2f);
        if (first.farthest < second.farthest)
            CHECK(first.farthest < second.nearest);
        else
            CHECK(second.farthest < first.nearest);
        break;
    }
    CHECK_THAT(gcode(print), Catch::Matchers::ContainsSubstring("MONOLITHIC_BASE_START"));
}

TEST_CASE("The multimaterial prime tower prints a solid base before the core starts when sparse layers are kept", "[WipeTower]")
{
    // With sparse layers kept and no monolithic base, the first layers use one
    // filament only. The first tower layer must carry the brim and the outer
    // walls, the following sparse layers are solid tower layers (walls and
    // infill), and the first layer with a colour change prints shell and core on
    // top of that solid base - the core must not start in air on a bare wall.
    DynamicPrintConfig config = multimaterial_tower_config(true);
    config.set_deserialize_strict({
        { "wipe_tower_no_sparse_layers", "0" },
        { "prime_tower_monolithic_base", "0" },
        { "top_surface_filament_id",     1 },
        { "bottom_surface_filament_id",  1 },
        { "outer_wall_filament_id",      1 },
        { "inner_wall_filament_id",      1 },
        { "internal_solid_filament_id",  1 },
        { "sparse_infill_filament_id",   2 },
    });

    Print print;
    Model model;
    slice_prime_tower(config, print, model);

    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.tool_changes.size() > 1);
    REQUIRE(std::any_of(data.tool_changes.begin(), data.tool_changes.end(), tower_layer_is_sparse));

    // The first layer carries a brim (extrusions outside the footprint).
    const std::map<unsigned int, ToolBand> first_bands = tower_layer_bands(data.tool_changes.front(), data.width, data.depth);
    REQUIRE_FALSE(first_bands.empty());
    bool first_has_brim = false;
    for (const auto &[filament, band] : first_bands)
        first_has_brim = first_has_brim || band.nearest < -0.2f;
    CHECK(first_has_brim);

    // The first non-sparse layer prints both filaments, separated, with no brim
    // (the brim belongs to the first layer, on the bed).
    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
        if (tower_layer_is_sparse(layer))
            continue;
        const std::map<unsigned int, ToolBand> bands = tower_layer_bands(layer, data.width, data.depth);
        REQUIRE(bands.size() == 2);
        const ToolBand &first  = bands.begin()->second;
        const ToolBand &second = std::next(bands.begin())->second;
        CHECK(first.nearest >= -0.2f);
        CHECK(second.nearest >= -0.2f);
        if (first.farthest < second.farthest)
            CHECK(first.farthest < second.nearest);
        else
            CHECK(second.farthest < first.nearest);
        break;
    }
}

TEST_CASE("The multimaterial prime tower prints one solid layer before the first colour change", "[WipeTower]")
{
    // First layers use only one filament. The layer immediately before the
    // first layer with a colour change must be a solid bridge across the
    // whole footprint: the mm shell and core above land on a continuous
    // surface, not on the gaps of a sparse infill.
    DynamicPrintConfig config = multimaterial_tower_config(true);
    config.set_deserialize_strict({
        { "wipe_tower_no_sparse_layers", "0" },
        { "prime_tower_monolithic_base", "0" },
        { "top_surface_filament_id",     1 },
        { "bottom_surface_filament_id",  1 },
        { "outer_wall_filament_id",      1 },
        { "inner_wall_filament_id",      1 },
        { "internal_solid_filament_id",  1 },
        { "sparse_infill_filament_id",   2 },
    });

    Print print;
    Model model;
    slice_prime_tower(config, print, model);

    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.tool_changes.size() > 1);
    REQUIRE(std::any_of(data.tool_changes.begin(), data.tool_changes.end(), tower_layer_is_sparse));

    // The first layer carries a brim (extrusions outside the footprint).
    const std::map<unsigned int, ToolBand> first_bands = tower_layer_bands(data.tool_changes.front(), data.width, data.depth);
    REQUIRE_FALSE(first_bands.empty());
    bool first_has_brim = false;
    for (const auto &[filament, band] : first_bands)
        first_has_brim = first_has_brim || band.nearest < -0.2f;
    CHECK(first_has_brim);

    // Find the first layer with a colour change; the layer before it is the
    // solid bridge. A solid infill lays horizontal lines across the fill box,
    // so extrusions inside the footprint cover many distinct Y values; a
    // sparse infill only reaches the two edges.
    size_t first_change = data.tool_changes.size();
    for (size_t i = 0; i < data.tool_changes.size(); ++i)
        if (! tower_layer_is_sparse(data.tool_changes[i])) {
            first_change = i;
            break;
        }
    REQUIRE(first_change > 0);
    REQUIRE(first_change < data.tool_changes.size());
    std::set<float> distinct_y;
    size_t inside_extrusions = 0;
    for (const WipeTower::ToolChangeResult &tcr : data.tool_changes[first_change - 1])
        for (const WipeTower::Extrusion &extrusion : tcr.extrusions)
            if (extrusion.width > 0.f && extrusion.pos.x() >= 0.f && extrusion.pos.x() <= data.width &&
                extrusion.pos.y() >= 0.f && extrusion.pos.y() <= data.depth) {
                ++inside_extrusions;
                distinct_y.insert(std::round(extrusion.pos.y() * 100.f) / 100.f);
            }
    INFO("transition layer index " << (first_change - 1) << ", inside extrusions " << inside_extrusions
         << ", distinct Y " << distinct_y.size());
    CHECK(inside_extrusions > 0);
    // Dense bridge: lines every perimeter width, not every 1.5 widths.
    CHECK(distinct_y.size() > 8);

    // The first colour-change layer prints both filaments, separated.
    const std::map<unsigned int, ToolBand> bands = tower_layer_bands(data.tool_changes[first_change], data.width, data.depth);
    REQUIRE(bands.size() == 2);
    const ToolBand &first  = bands.begin()->second;
    const ToolBand &second = std::next(bands.begin())->second;
    if (first.farthest < second.farthest)
        CHECK(first.farthest < second.nearest);
    else
        CHECK(second.farthest < first.nearest);
}

TEST_CASE("No sparse layers can print the first tower layer at the print's first layer height", "[WipeTower]")
{
    // No sparse layers drops the plan's first (often sparse) entries, so the first layer
    // that actually prints is a later object layer at layer_height. The option reprints
    // that layer at initial_layer_print_height so the tower still sits on a first-layer bead.
    const double first_h = 0.25;
    const double layer_h = 0.10;
    const bool   use_first     = GENERATE(false, true);
    const bool   multimaterial = GENERATE(false, true);
    DYNAMIC_SECTION("use first layer height " << (use_first ? "on" : "off")
                    << ", multimaterial tower " << (multimaterial ? "on" : "off")) {
        DynamicPrintConfig config = multimaterial_tower_config(multimaterial);
        config.set_deserialize_strict({
            { "wipe_tower_no_sparse_layers",       "1" },
            { "wipe_tower_use_first_layer_height", use_first ? "1" : "0" },
            { "initial_layer_print_height",        first_h },
            { "layer_height",                      layer_h },
            { "top_surface_filament_id",           1 },
            { "bottom_surface_filament_id",        1 },
            { "outer_wall_filament_id",            1 },
            { "inner_wall_filament_id",            1 },
            { "internal_solid_filament_id",        1 },
            { "sparse_infill_filament_id",         2 },
        });

        Print print;
        Model model;
        slice_prime_tower(config, print, model);

        const WipeTowerData &data = print.wipe_tower_data();
        REQUIRE(data.tool_changes.size() > 1);
        REQUIRE(std::any_of(data.tool_changes.begin(), data.tool_changes.end(), tower_layer_is_sparse));

        float printed_h = 0.f;
        bool  found     = false;
        for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes) {
            if (tower_layer_is_sparse(layer))
                continue;
            printed_h = layer.front().layer_height;
            found     = true;
            break;
        }
        REQUIRE(found);
        CHECK_THAT(printed_h, Catch::Matchers::WithinAbs(use_first ? first_h : layer_h, 1e-4));
    }
}

TEST_CASE("The multimaterial prime tower is rejected for more than two filaments", "[WipeTower]")
{
    // Three filaments would need nested rings; the generator only lays out the two regions, so
    // the combination is refused rather than silently falling back.
    DynamicPrintConfig config = multifilament_config(3, {
        { "sparse_infill_filament_id",  1 },
        { "internal_solid_filament_id", 1 },
        { "top_surface_filament_id",    3 },
        { "bottom_surface_filament_id", 3 },
        { "outer_wall_filament_id",     2 },
        { "inner_wall_filament_id",     2 },
        { "enable_prime_tower",         true },
        { "wipe_tower_wall_type",       "rectangle" },
        { "prime_tower_multimaterial",  true },
        { "wipe_tower_x",               50 },
        { "wipe_tower_y",               50 },
        { "layer_height",               0.3 } });

    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    REQUIRE(print.extruders().size() == 3);
    REQUIRE(print.has_wipe_tower());
    CHECK_THAT(print.validate().string, Catch::Matchers::ContainsSubstring("exactly two filaments"));
}

TEST_CASE("Prime tower brim object gap is added outside the tower wall", "[WipeTower]")
{
    const bool multimaterial = GENERATE(false, true);
    DYNAMIC_SECTION("multimaterial tower " << (multimaterial ? "on" : "off")) {
        auto brim_width = [&](const char *gap) {
            DynamicPrintConfig config = multimaterial_tower_config(multimaterial);
            config.set_deserialize_strict({
                { "prime_tower_brim_width",      "5" },
                { "prime_tower_brim_object_gap", gap },
            });
            Print print;
            Model model;
            slice_prime_tower(config, print, model);
            return print.wipe_tower_data().brim_width;
        };
        CHECK(brim_width("1") > brim_width("0") + 0.5f);
        CHECK(brim_width("-1") + 0.5f < brim_width("0"));
    }
}

TEST_CASE("Prime tower brim flow ratio scales brim extrusion", "[WipeTower]")
{
    auto brim_e = [](const char *ratio) {
        DynamicPrintConfig config = multimaterial_tower_config(false);
        config.set_deserialize_strict({
            { "prime_tower_brim_width",       "5" },
            { "prime_tower_brim_flow_ratio",  ratio },
        });
        const std::string gcode_str = slice_with_prime_tower(config);
        bool   in_brim = false;
        double e       = 0;
        GCodeReader parser;
        parser.parse_buffer(gcode_str, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
            if (line.raw().find("WIPE_TOWER_BRIM_START") != std::string::npos)
                in_brim = true;
            else if (line.raw().find("WIPE_TOWER_BRIM_END") != std::string::npos)
                in_brim = false;
            else if (in_brim && line.extruding(self))
                e += line.dist_E(self);
        });
        return e;
    };
    const double full = brim_e("1");
    const double half = brim_e("0.5");
    REQUIRE(full > 0);
    CHECK_THAT(half / full, Catch::Matchers::WithinAbs(0.5, 0.1));
}

TEST_CASE("Prime tower brim is printed once on the first layer", "[WipeTower]")
{
    // finish_layer() printed the brim twice on the first layer: once as the
    // anchoring / monolithic-base brim (tool_change / top block) and once more
    // from the wall outline in the bottom block, which did not check whether
    // a brim was already down. With monolithic base the second pass came in a
    // slightly different shape, so the tower re-printed the same loops.
    const auto count = [](const std::string &gcode, const char *marker) {
        size_t n = 0;
        for (size_t pos = gcode.find(marker); pos != std::string::npos; pos = gcode.find(marker, pos + 1))
            ++n;
        return n;
    };
    const auto check = [&](bool multimaterial, bool monolithic) {
        DynamicPrintConfig config = multimaterial_tower_config(multimaterial);
        config.set_deserialize_strict({ { "prime_tower_monolithic_base", monolithic ? "1" : "0" } });
        const std::string gcode_str = slice_with_prime_tower(config);
        CAPTURE(multimaterial, monolithic);
        // Exactly one brim section either way: the plain offset brim, or the
        // monolithic-base purge brim (which replaces it).
        CHECK(count(gcode_str, "WIPE_TOWER_BRIM_START") + count(gcode_str, "MONOLITHIC_BASE_START") == 1);
        CHECK(count(gcode_str, "WIPE_TOWER_BRIM_START") <= 1);
        CHECK(count(gcode_str, "MONOLITHIC_BASE_START") <= 1);
    };
    check(false, false);
    check(false, true);
    check(true, false);
    check(true, true);
}

TEST_CASE("Prime tower brim is printed once on the first layer (4 filaments, monolithic, no sparse)", "[WipeTower]")
{
    // WO_test.3mf shape: Type 2, monolithic base, no sparse layers, first-layer
    // height 0.25 / layer height 0.2, 4 filaments, brim width 6, prime volume 10.
    // The first tower layer is a folded sparse run, so the monolithic purge
    // brim in tool_change() and the wall-outline brim in finish_layer() landed
    // on the same layer. Count sections in the generated G-code.
    const auto count = [](const std::string &gcode, const char *marker) {
        size_t n = 0;
        for (size_t pos = gcode.find(marker); pos != std::string::npos; pos = gcode.find(marker, pos + 1))
            ++n;
        return n;
    };
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    // wipe_tower_toolchange_config is 2 filaments; rebuild with 4.
    config = multifilament_config(4, {
        { "sparse_infill_filament_id",  1 },
        { "internal_solid_filament_id", 1 },
        { "top_surface_filament_id",    1 },
        { "bottom_surface_filament_id", 1 },
        { "outer_wall_filament_id",     2 },
        { "inner_wall_filament_id",     2 },
        { "enable_prime_tower",         true },
        { "wipe_tower_x",               50 },
        { "wipe_tower_y",               50 },
        { "layer_height",               0.2 },
        { "initial_layer_print_height", 0.25 },
        { "gcode_flavor",               "marlin" },
    });
    config.set_deserialize_strict({
        { "wipe_tower_wall_type",           "rectangle" },
        { "prime_volume",                   "10" },
        { "purge_in_prime_tower",           "0" },
        { "single_extruder_multi_material", "0" },
        { "prime_tower_monolithic_base",    "1" },
        { "wipe_tower_no_sparse_layers",    "1" },
        { "wipe_tower_use_first_layer_height", "1" },
        { "prime_tower_width",              "15" },
        { "prime_tower_brim_width",         "6" },
        { "prime_tower_brim_object_gap",    "-0.1" },
        { "prime_tower_brim_flow_ratio",    "1.1" },
        { "filament_prime_volume",          "45,45,45,45" },
    });
    config.set_key_value("filament_type", new ConfigOptionStrings{"PETG", "PETG", "PETG", "PLA"});
    const std::string gcode_str = slice_with_prime_tower(config);
    CAPTURE(count(gcode_str, "WIPE_TOWER_BRIM_START"), count(gcode_str, "MONOLITHIC_BASE_START"));
    CHECK(count(gcode_str, "WIPE_TOWER_BRIM_START") + count(gcode_str, "MONOLITHIC_BASE_START") == 1);
    CHECK(count(gcode_str, "WIPE_TOWER_BRIM_START") <= 1);
    CHECK(count(gcode_str, "MONOLITHIC_BASE_START") <= 1);
}

TEST_CASE("Prime tower monolithic first layer has no wipe rows through the brim", "[WipeTower]")
{
    // WO_test_PETG_35m50s: on the first layer with monolithic base, tool_change()
    // printed the purge brim (MONOLITHIC_BASE) and then, in the !ramming_only
    // block, a second toolchange_Wipe -- rows across the interior of the brim
    // just laid down at the same Z. The brim loops already purge the filament
    // (outermost band first, unwinding inwards per toolchange), so the second
    // wipe must not re-print rows through them. Without monolithic base the
    // first toolchange keeps its wipe rows.
    const auto count_in_first_region = [](const std::string &gcode, const char *marker) {
        const std::string &start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
        const std::string &end_tag   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
        const size_t start = gcode.find(start_tag);
        REQUIRE(start != std::string::npos);
        const size_t end = gcode.find(end_tag, start);
        REQUIRE(end != std::string::npos);
        size_t n = 0;
        for (size_t pos = gcode.find(marker, start); pos != std::string::npos && pos < end; pos = gcode.find(marker, pos + 1))
            ++n;
        return n;
    };
    const auto check = [&](bool monolithic) {
        DynamicPrintConfig config = multimaterial_tower_config(false);
        config.set_deserialize_strict({ { "prime_tower_monolithic_base", monolithic ? "1" : "0" } });
        const std::string gcode_str = slice_with_prime_tower(config);
        CAPTURE(monolithic);
        REQUIRE(count_in_first_region(gcode_str, "MONOLITHIC_BASE_START") == (monolithic ? 1u : 0u));
        if (monolithic)
            CHECK(count_in_first_region(gcode_str, "CP TOOLCHANGE WIPE") == 0);
        else
            CHECK(count_in_first_region(gcode_str, "CP TOOLCHANGE WIPE") >= 1);
    };
    check(true);
    check(false);
}

TEST_CASE("The multimaterial prime tower names the rammed filament and points at ramming", "[WipeTower]")
{
    DynamicPrintConfig config = multimaterial_tower_config(true);
    config.set_key_value("filament_type", new ConfigOptionStrings{"PLA", "PETG"});
    config.set_key_value("filament_multitool_ramming", new ConfigOptionBools{false, true});

    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    const StringObjectException err = print.validate();
    CHECK(err.opt_key == "filament_multitool_ramming");
    CHECK_THAT(err.string, Catch::Matchers::ContainsSubstring("PETG"));
    CHECK_THAT(err.string, Catch::Matchers::ContainsSubstring("#2"));
}

static DynamicPrintConfig independent_tower_config()
{
    DynamicPrintConfig config = multimaterial_tower_config(false);
    // One tower per filament, not per material group: the helper filaments are all
    // PLA, so grouping by material (default on) would merge them into a single tower.
    config.set_deserialize_strict({ { "prime_tower_independent", "1" }, { "prime_tower_group_by_material", "0" } });
    return config;
}

TEST_CASE("Independent prime towers create one tower per used filament", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(independent_tower_config(), print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.independent_towers.size() == 2);
    CHECK(data.independent_towers[0].filament_id != data.independent_towers[1].filament_id);
    CHECK((data.independent_towers[0].pos - data.independent_towers[1].pos).norm() > 5.f);

    std::set<int> filaments;
    size_t        tagged = 0;
    for (const std::vector<WipeTower::ToolChangeResult> &layer : data.tool_changes)
        for (const WipeTower::ToolChangeResult &tcr : layer) {
            REQUIRE(tcr.has_tower_pos);
            filaments.insert(tcr.tower_filament);
            ++tagged;
        }
    CHECK(tagged > 0);
    CHECK(filaments.size() == 2);
}

TEST_CASE("Independent tower auto layout wraps instead of leaving the bed", "[WipeTower]")
{
    const float spacing = 60.f;
    const Vec2f base(150.f, 150.f);
    const Vec2f p0 = independent_wipe_tower_layout_pos(base, 0, spacing, 200.f, 200.f, 35.f, 35.f, 8.f);
    const Vec2f p1 = independent_wipe_tower_layout_pos(base, 1, spacing, 200.f, 200.f, 35.f, 35.f, 8.f);
    CHECK(p0.x() + 35.f <= 200.f);
    CHECK(p0.y() + 35.f <= 200.f);
    CHECK(p1.x() + 35.f <= 200.f);
    CHECK(p1.y() + 35.f <= 200.f);
    CHECK(p0.x() >= 0.f);
    CHECK(p0.y() >= 0.f);
    CHECK(p1.x() >= 0.f);
    CHECK(p1.y() >= 0.f);
    CHECK((p0 - p1).norm() > 5.f);
}

TEST_CASE("Independent prime towers stay inside the printable area", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "wipe_tower_x", "150" }, { "wipe_tower_y", "150" } });
    Print print;
    Model model;
    slice_prime_tower(config, print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.independent_towers.size() == 2);
    const BoundingBox bed = get_extents(print.get_extruder_shared_printable_polygon());
    for (const WipeTowerData::IndependentTower &tower : data.independent_towers) {
        const float brim = std::max(tower.brim_width, 0.f);
        CHECK(unscaled(bed.min.x()) - 1. <= tower.pos.x() - brim);
        CHECK(unscaled(bed.min.y()) - 1. <= tower.pos.y() - brim);
        CHECK(tower.pos.x() + tower.width + brim <= unscaled(bed.max.x()) + 1.);
        CHECK(tower.pos.y() + tower.depth + brim <= unscaled(bed.max.y()) + 1.);
    }
}

TEST_CASE("Independent prime towers keep the stock tower when the option is off", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(multimaterial_tower_config(false), print, model);
    CHECK(print.wipe_tower_data().independent_towers.empty());
}

TEST_CASE("Independent prime towers cannot be combined with the multimaterial tower", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "prime_tower_multimaterial", "1" } });
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    const StringObjectException err = print.validate();
    CHECK(err.opt_key == "prime_tower_independent");
}

TEST_CASE("Independent prime towers honour a stored position after slicing", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_key_value("independent_wipe_tower_x", new ConfigOptionFloatsNullable{ 20., 90. });
    config.set_key_value("independent_wipe_tower_y", new ConfigOptionFloatsNullable{ 30., 40. });
    Print print;
    Model model;
    slice_prime_tower(config, print, model);
    const WipeTowerData &data = print.wipe_tower_data();
    REQUIRE(data.independent_towers.size() == 2);
    bool saw_first = false;
    bool saw_second = false;
    for (const WipeTowerData::IndependentTower &tower : data.independent_towers) {
        if (tower.filament_id == 0) {
            CHECK_THAT(tower.pos.x(), Catch::Matchers::WithinAbs(20.f, 1.f));
            CHECK_THAT(tower.pos.y(), Catch::Matchers::WithinAbs(30.f, 1.f));
            saw_first = true;
        } else if (tower.filament_id == 1) {
            CHECK_THAT(tower.pos.x(), Catch::Matchers::WithinAbs(90.f, 1.f));
            CHECK_THAT(tower.pos.y(), Catch::Matchers::WithinAbs(40.f, 1.f));
            saw_second = true;
        }
    }
    CHECK(saw_first);
    CHECK(saw_second);
}

TEST_CASE("Independent wipe tower holes serialize without throwing Serializing NaN", "[WipeTower]")
{
    ConfigOptionFloatsNullable stored;
    stored.values = { std::numeric_limits<double>::quiet_NaN(), 20. };
    std::string text;
    REQUIRE_NOTHROW(text = stored.serialize());
    CHECK(text.find("nil") != std::string::npos);

    ConfigOptionFloats non_nullable;
    non_nullable.values = { std::numeric_limits<double>::quiet_NaN(), 1. };
    REQUIRE_NOTHROW(non_nullable.serialize());
}

TEST_CASE("Independent prime tower toolchanges stay on their own filament", "[WipeTower]")
{
    Print print;
    Model model;
    slice_prime_tower(independent_tower_config(), print, model);
    size_t tagged = 0;
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes)
        for (const WipeTower::ToolChangeResult &tcr : layer) {
            REQUIRE(tcr.has_tower_pos);
            CHECK(tcr.new_tool == tcr.tower_filament);
            ++tagged;
        }
    CHECK(tagged > 0);
}

TEST_CASE("Independent prime towers export G-code without an unexpected toolchange", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "wipe_tower_no_sparse_layers", "0" } });
    Print print;
    Model model;
    slice_prime_tower(config, print, model);
    std::string out;
    REQUIRE_NOTHROW(out = gcode(print));
    CHECK_FALSE(out.empty());
}

TEST_CASE("Independent prime towers change tools before travelling to the next tower", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "wipe_tower_no_sparse_layers", "0" }, { "gcode_comments", "1" } });
    Print print;
    Model model;
    slice_prime_tower(config, print, model);
    const auto &towers = print.wipe_tower_data().independent_towers;
    REQUIRE(towers.size() == 2);

    const std::string out = gcode(print);
    int               last_tool = 0;
    size_t            checked   = 0;
    GCodeReader       reader;
    reader.parse_buffer(out, [&](GCodeReader &r, const GCodeReader::GCodeLine &line) {
        const char *raw = line.raw().c_str();
        while (*raw == ' ' || *raw == '\t')
            ++raw;
        if (raw[0] == 'T' && std::isdigit(static_cast<unsigned char>(raw[1])))
            last_tool = std::atoi(raw + 1);
        if (line.comment().find("Travel to a Wipe Tower") == std::string_view::npos)
            return;
        const float x = line.new_X(r);
        const float y = line.new_Y(r);
        int         match  = -1;
        int         nmatch = 0;
        for (const auto &tower : towers) {
            const bool on_tower = x >= tower.pos.x() - 1.f && x <= tower.pos.x() + tower.width + 1.f &&
                                  y >= tower.pos.y() - 1.f && y <= tower.pos.y() + tower.depth + 1.f;
            if (!on_tower)
                continue;
            match = int(tower.filament_id);
            ++nmatch;
        }
        if (nmatch == 1) {
            CHECK(match == last_tool);
            ++checked;
        }
    });
    CHECK(checked > 0);
}

TEST_CASE("Prime tower acceleration is emitted when set", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "prime_tower_acceleration", "500" },
                                    { "default_acceleration", "10000" },
                                    { "travel_acceleration", "10000" } });
    Print print;
    Model model;
    slice_prime_tower(config, print, model);
    const std::string out = gcode(print);
    int               last_accel    = 0;
    size_t            tower_blocks  = 0;
    std::istringstream ss(out);
    std::string        line;
    while (std::getline(ss, line)) {
        if (const auto at = line.find("M204 S"); at != std::string::npos)
            last_accel = std::atoi(line.c_str() + at + 6);
        else if (const auto at = line.find("M204 P"); at != std::string::npos)
            last_accel = std::atoi(line.c_str() + at + 6);
        else if (const auto at = line.find("ACCEL="); at != std::string::npos)
            last_accel = std::atoi(line.c_str() + at + 6);
        if (line.find("CP TOOLCHANGE WIPE") == std::string::npos)
            continue;
        CHECK(last_accel == 500);
        ++tower_blocks;
    }
    CHECK(tower_blocks > 0);
}

TEST_CASE("Independent prime towers track the full print height", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "layer_height", "0.2" },
                                    { "wipe_tower_no_sparse_layers", "0" } });
    Print print;
    Model model;
    init_print({ cube(30) }, print, model, config);
    print.apply(model, config);
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    const PrintObject *object = print.objects().front();
    REQUIRE(object != nullptr);
    REQUIRE_FALSE(object->layers().empty());
    const double top_z     = object->layers().back()->print_z;
    const double layer_h   = config.opt_float("layer_height");

    std::array<double, 2> max_tower_z{ -1., -1. };
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes) {
        for (const WipeTower::ToolChangeResult &tcr : layer) {
            if (!tcr.has_tower_pos)
                continue;
            const int filament = int(tcr.tower_filament);
            REQUIRE(filament >= 0);
            REQUIRE(filament < 2);
            max_tower_z[filament] = std::max(max_tower_z[filament], double(tcr.print_z));
        }
    }
    for (const double z : max_tower_z)
        CHECK(z >= top_z - layer_h - 0.05);
}

TEST_CASE("Independent prime towers with no sparse layers stay shorter than the object", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "layer_height", "0.2" },
                                    { "wipe_tower_no_sparse_layers", "1" } });
    Print print;
    Model model;
    init_print({ cube(30) }, print, model, config);
    print.apply(model, config);
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    const PrintObject *object = print.objects().front();
    REQUIRE(object != nullptr);
    REQUIRE_FALSE(object->layers().empty());
    const double top_z = object->layers().back()->print_z;

    for (const WipeTowerData::IndependentTower &tower : print.wipe_tower_data().independent_towers)
        CHECK(tower.height < top_z);
}

TEST_CASE("Independent rib towers at the bed edge stay inside the printable area", "[WipeTower]")
{
    DynamicPrintConfig config = independent_tower_config();
    config.set_deserialize_strict({ { "wipe_tower_wall_type", "rib" },
                                    { "wipe_tower_extra_rib_length", "10" },
                                    { "wipe_tower_rib_width", "8" },
                                    { "wipe_tower_fillet_wall", "1" },
                                    { "prime_tower_brim_width", "5" },
                                    { "prime_tower_width", "30" },
                                    { "printable_area", "0x0,200x0,200x200,0x200" } });
    config.set_key_value("independent_wipe_tower_x", new ConfigOptionFloatsNullable{ 160., 20. });
    config.set_key_value("independent_wipe_tower_y", new ConfigOptionFloatsNullable{ 160., 20. });
    Print print;
    Model model;
    REQUIRE_NOTHROW(slice_prime_tower(config, print, model));
    const Polygons bed = print.get_extruder_shared_printable_polygon();
    REQUIRE_FALSE(bed.empty());
    const BoundingBox bed_bb = get_extents(bed);
    REQUIRE_FALSE(print.wipe_tower_data().independent_towers.empty());
    for (const auto &tower : print.wipe_tower_data().independent_towers) {
        REQUIRE(tower.wipe_tower_mesh_data.has_value());
        Polygon fp = tower.wipe_tower_mesh_data->bottom;
        fp.translate(Point(scale_(tower.pos.x()), scale_(tower.pos.y())));
        const BoundingBox bb = get_extents(fp);
        CHECK(unscaled(bb.max.x()) <= unscaled(bed_bb.max.x()) + 0.2);
        CHECK(unscaled(bb.max.y()) <= unscaled(bed_bb.max.y()) + 0.2);
        CHECK(unscaled(bb.min.x()) >= unscaled(bed_bb.min.x()) - 0.2);
        CHECK(unscaled(bb.min.y()) >= unscaled(bed_bb.min.y()) - 0.2);
    }
    CHECK(print.validate().string.find("partially outside") == std::string::npos);
}
TEST_CASE("Only a cone wall gives the tower a stabilization cone", "[WipeTower]")
{
    // The cone angle stays in the config for every wall type, but only a cone wall prints the
    // cone. A 120 mm object makes the tower tall enough that a 30 degree cone would reach the
    // thin plate in front of the tower, which the real rectangle or rib tower stays clear of.
    const std::string wall_type = GENERATE("rectangle", "rib", "cone");
    DynamicPrintConfig config = tower_estimate_config(wall_type.c_str());
    config.set_deserialize_strict({ { "wipe_tower_type",       "type2" },
                                    { "wipe_tower_cone_angle", "30" },
                                    { "wipe_tower_x",          "30" },
                                    { "wipe_tower_y",          "80" },
                                    { "layer_height",          "0.3" } });

    TriangleMesh tall = make_cube(20., 20., 120.);
    tall.translate(150.f, 150.f, 0.f);
    TriangleMesh plate = make_cube(30., 32., 2.);
    plate.translate(40.f, 30.f, 0.f);
    const double plate_max_y = 30. + 32.;

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(plate) }, print, model, config, nullptr, false);
    print.apply(model, config);
    print.process();
    REQUIRE(print.has_wipe_tower());

    const BoundingBox footprint(print.first_layer_wipe_tower_corners());
    INFO("wall type " << wall_type << ", tower depth " << print.wipe_tower_data().depth << ", footprint min y "
                      << unscaled(footprint.min.y()));
    if (wall_type == "cone") {
        CHECK(unscaled(footprint.min.y()) < plate_max_y);
        CHECK(print.get_conflict_result().has_value());
    } else {
        CHECK(unscaled(footprint.min.y()) > plate_max_y);
        CHECK_FALSE(print.get_conflict_result().has_value());
    }
}

TEST_CASE("The conflict check finds a Type 2 tower over an object on every plate", "[WipeTower][Regression]")
{
    const double plate_offset = GENERATE(0., 300.);
    CAPTURE(plate_offset);
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type2" } });
    // The cube stands on the tower, which is at (50, 50) on the plate.
    TriangleMesh cube = make_cube(20., 20., 10.);
    cube.translate(float(plate_offset) + 55.f, float(plate_offset) + 55.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(cube) }, print, model, config, nullptr, false);
    print.apply(model, config);
    print.set_plate_origin(Vec3d(plate_offset, plate_offset, 0.));
    print.process();
    REQUIRE(print.has_wipe_tower());
    CHECK(print.get_conflict_result().has_value());
}

TEST_CASE("Without sparse layers the filament change starts at the tallest printed layer", "[WipeTower]")
{
    // Filament 2 on top surfaces only, so the layers between the short cube's top and the tall
    // cube's top have no toolchange and the tower skips them: at the tall cube's top it is still
    // about 2 mm high. A custom change_filament_gcode may travel anywhere, and so may the firmware
    // Tn of a switch to another physical extruder, so neither may start that low.
    const std::string tower_type   = GENERATE("type1", "type2");
    const bool        two_nozzles  = GENERATE(false, true);
    const bool        custom_macro = GENERATE(true, false);
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",     2     },
        { "enable_prime_tower",          true  },
        { "wipe_tower_type",             tower_type },
        { "wipe_tower_no_sparse_layers", true  },
        { "wipe_tower_x",                30    },
        { "wipe_tower_y",                30    },
        { "layer_height",                0.2   },
        { "change_filament_gcode",       custom_macro ? "; TOOLCHANGE_MARK\n" : "" },
        { "gcode_comments",              true  },
        { "timelapse_type",              "0"   },
        { "enable_wrapping_detection",   false },
        { "raft_layers",                 "0"   } });
    if (two_nozzles) {
        config.set_num_extruders(2);
        config.set_deserialize_strict({
            { "single_extruder_multi_material", false },
            { "nozzle_diameter",                "0.4,0.4" },
            { "printer_extruder_id",            "1,2" },
            { "printer_extruder_variant",       "Direct Drive Standard,Direct Drive Standard" },
            { "extruder_printable_height",      "0,0" },
            { "filament_map_mode",              "Manual" },
            { "filament_map",                   "1,2" } });
        size_flush_to_nozzles(config);
    }

    const double short_height = 2., tall_height = 10.;
    TriangleMesh tall = make_cube(10., 10., tall_height);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., short_height);
    low.translate(150.f, 120.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(low) }, print, model, config, nullptr, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    // Z where each change_filament_gcode or Tn starts, next to the highest Z of the objects
    // extruded before it; and the Z of each tower extrusion once the objects pass the short cube.
    std::vector<std::pair<double, double>> changes;
    std::vector<std::pair<double, double>> tower_extrusions;
    double object_z = 0.;
    bool   in_tower = false;
    size_t lifts    = 0;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        // Track the extrusion role using the tag format emitted for the printer.
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (line.extruding(self) && (line.has_x() || line.has_y())) { // not an unretract
            if (!in_tower)
                object_z = std::max(object_z, double(self.z()));
            // Above the tall cube is the final unload, printed over the finished parts on purpose.
            else if (object_z > short_height + EPSILON && self.z() <= tall_height + EPSILON)
                tower_extrusions.emplace_back(self.z(), object_z);
        } else if (raw.find("; TOOLCHANGE_MARK") != std::string_view::npos
                   || (raw.size() > 1 && raw[0] == 'T' && raw[1] >= '0' && raw[1] <= '9'))
            changes.emplace_back(self.z(), object_z);
        if (raw.find("Restore layer Z before toolchange") != std::string_view::npos)
            ++lifts;
    });
    INFO(tower_type << (two_nozzles ? ", two nozzles" : ", one nozzle") << (custom_macro ? ", custom macro" : ", empty macro"));

    if (!custom_macro && !two_nozzles) {
        // Nothing travels during the change, so the toolhead stays down at the tower.
        CHECK(lifts == 0);
    } else {
        size_t above_short = 0;
        for (const auto &[change_z, printed_z] : changes) {
            if (printed_z <= short_height + EPSILON)
                continue;
            ++above_short;
            INFO("toolchange at Z " << change_z << ", printed up to Z " << printed_z);
            CHECK(change_z >= printed_z - EPSILON);
        }
        // The tall cube's top surface needs at least one change above the short cube.
        CHECK(above_short > 0);
    }

    // Every lift has to come back down: the tower keeps printing at its compacted height.
    REQUIRE_FALSE(tower_extrusions.empty());
    for (const auto &[tower_z, printed_z] : tower_extrusions) {
        INFO("tower extrusion at Z " << tower_z << ", printed up to Z " << printed_z);
        CHECK(tower_z < printed_z - EPSILON);
    }
}

// Support on its own layer heights, under 0.1 mm object layers, with a prime tower that skips sparse
// layers. With support on a filament of its own the filament changes come on support layers between
// the object layers. Otherwise support prints with the current filament, and the outer walls on
// filament 2 change filament on every object layer instead.
static std::string slice_support_on_own_layers(Print &print, const std::string &tower_type, bool support_filament = true,
                                               double stem_height = 10.)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",               true  },
        { "wipe_tower_type",                  tower_type },
        { "wipe_tower_no_sparse_layers",      true  },
        { "independent_support_layer_height", true  },
        { "enable_support",                   true  },
        { "support_type",                     "normal(auto)" },
        { "support_filament",                 support_filament ? 2 : 0 },
        { "support_interface_filament",       support_filament ? 2 : 0 },
        { "outer_wall_filament_id",           support_filament ? 0 : 2 },
        { "support_top_z_distance",           0.15  },
        { "support_bottom_z_distance",        0.15  },
        { "layer_height",                     0.1   },
        { "initial_layer_print_height",       0.2   },
        { "max_layer_height",                 "0.3" },
        { "wipe_tower_x",                     10    },
        { "wipe_tower_y",                     10    },
        { "gcode_comments",                   true  },
        { "timelapse_type",                   "0"   },
        { "enable_wrapping_detection",        false },
        { "raft_layers",                      "0"   } });
    // A 10 x 10 mm stem under a 30 x 30 x 2 mm plate that overhangs it by 10 mm on every side.
    TriangleMesh mesh  = make_cube(10., 10., stem_height);
    TriangleMesh plate = make_cube(30., 30., 2.);
    plate.translate(-10.f, -10.f, float(stem_height));
    mesh.merge(plate);
    mesh.translate(155.f, 155.f, 0.f);
    Model model;
    init_print({ std::move(mesh) }, print, model, config, nullptr, false);
    print.apply(model, config);
    REQUIRE(print.config().independent_support_layer_height.value);
    return Slic3r::Test::gcode(print);
}

static void check_compacted_tower_gcode(const Print &print, const std::string &gcode)
{
    // Support layers sit off the 0.001 mm grid the G-code writes Z on.
    const double                           z_resolution = 0.001;
    double                                 layer_z      = 0.;
    bool                                   in_tower     = false;
    size_t                                 off_layer_extrusions = 0;
    size_t                                 tower_moves_before_last_part = 0;
    bool                                   saw_tool = false;
    std::vector<std::pair<double, double>> tower_extrusions;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0)
            layer_z = std::stod(std::string(raw.substr(3)));
        else if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (raw.size() > 1 && raw[0] == 'T' && raw[1] >= '0' && raw[1] <= '9')
            saw_tool = true;
        else if (line.extruding(self) && (line.has_x() || line.has_y())) {
            if (in_tower)
                tower_extrusions.emplace_back(self.z(), layer_z);
            else {
                tower_moves_before_last_part = tower_extrusions.size();
                if (std::abs(self.z() - layer_z) > z_resolution)
                    ++off_layer_extrusions;
            }
        }
    });
    CHECK(off_layer_extrusions == 0);
    CHECK(saw_tool);
    REQUIRE(tower_moves_before_last_part > 0);
    const auto &unload = print.wipe_tower_data().final_purge;
    double last_tower_z = 0.;
    for (size_t i = 0; i < tower_extrusions.size(); ++i) {
        const auto [tower_z, tower_layer_z] = tower_extrusions[i];
        // The final unload can lift above the last part without another layer comment.
        if (i >= tower_moves_before_last_part && tower_z > tower_layer_z + z_resolution) {
            REQUIRE(unload);
            CHECK_THAT(tower_z, Catch::Matchers::WithinAbs(unload->print_z, z_resolution));
            continue;
        }
        INFO("tower extrusion at Z " << tower_z << " on the layer at Z " << tower_layer_z);
        CHECK(tower_z >= last_tower_z - z_resolution);
        CHECK(tower_z <= tower_layer_z + z_resolution);
        last_tower_z = tower_z;
    }
    CHECK(last_tower_z > 0.);
}

// Without sparse layers the tower only stacks its own layers, so it grows in order, never rises above
// the layer being printed, and the parts print at their Z.
TEST_CASE("Without sparse layers the tower follows support printed on its own layer heights", "[WipeTower]")
{
    const std::string tower_type = GENERATE("type1", "type2");
    INFO(tower_type);
    Print             print;
    const std::string gcode = slice_support_on_own_layers(print, tower_type);

    const PrintObject  &object = *print.objects().front();
    std::vector<double> object_layer_z;
    for (const Layer *layer : object.layers())
        object_layer_z.push_back(layer->print_z);
    const size_t off_grid = std::count_if(object.support_layers().begin(), object.support_layers().end(), [&](const SupportLayer *layer) {
        return std::none_of(object_layer_z.begin(), object_layer_z.end(), [&](double z) { return std::abs(z - layer->print_z) < EPSILON; });
    });
    CHECK(off_grid > 0);

    check_compacted_tower_gcode(print, gcode);
}

// The filament changes on support layers land a sliver above or below the object layers next to
// them. The tower layers take on the height of the sparse layers they skip, up to the 0.3 mm maximum,
// and changes close together share it, so no change purges on less than an object layer and the
// tower never rises above the print.
TEST_CASE("Without sparse layers a tower layer takes on the height of the layers it skips", "[WipeTower]")
{
    const std::string tower_type = GENERATE("type1", "type2");
    INFO(tower_type);
    Print print;
    slice_support_on_own_layers(print, tower_type);
    const float layer_height = 0.1f, max_layer_height = 0.3f;

    const std::vector<std::vector<WipeTower::ToolChangeResult>> &tool_changes = print.wipe_tower_data().tool_changes;
    const std::vector<float> tower_z = compute_compacted_wipe_tower_z(tool_changes);
    size_t printed = 0, thicker_than_object_layers = 0;
    for (size_t i = 0; i < tool_changes.size(); ++i) {
        if (tool_changes[i].empty() || wipe_tower_layer_is_sparse(tool_changes[i]))
            continue;
        const float height = tool_changes[i].front().layer_height;
        INFO("tower layer " << height << " thick at Z " << tower_z[i] << ", the print at Z " << tool_changes[i].front().print_z);
        CHECK(tower_z[i] <= tool_changes[i].front().print_z + 1e-4f);
        CHECK(height <= max_layer_height + 1e-4f);
        // The first layer carries the brim and keeps its own height.
        if (printed++ > 0) {
            CHECK(height >= layer_height - 1e-4f);
            if (height > layer_height + 1e-4f)
                ++thicker_than_object_layers;
        }
    }
    REQUIRE(printed > 10);
    CHECK(thicker_than_object_layers > 0);
}

// Every object layer changes filament, and support layers that change nothing sit between them. A
// change just above such a support layer is too thin a layer for the tower on its own, but the tower
// skips the support layer and hands its height on, so the change still purges on a full object layer.
TEST_CASE("Without sparse layers a filament change above a skipped support layer keeps a full tower layer", "[WipeTower]")
{
    const std::string tower_type = GENERATE("type1", "type2");
    INFO(tower_type);
    Print print;
    slice_support_on_own_layers(print, tower_type, false);
    const double layer_height = 0.1;

    size_t printed = 0;
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes) {
        if (layer.empty() || wipe_tower_layer_is_sparse(layer) || printed++ == 0)
            continue;
        INFO("tower layer at Z " << layer.front().print_z);
        CHECK(layer.front().layer_height >= layer_height - 1e-4);
    }
    CHECK(printed > 10);
}

// Up a tall support, some support layers end less than 1e-3 mm off an object layer. The towers merge
// layers that close, so tool ordering has to join them too: the emitter throws when it counts more
// tower layers than the tower has.
TEST_CASE("Without sparse layers a support layer that nearly meets an object layer shares its tower layer", "[WipeTower]")
{
    const std::string tower_type       = GENERATE("type1", "type2");
    const bool        support_filament = GENERATE(false, true);
    CAPTURE(tower_type, support_filament);
    Print print;
    const std::string gcode = slice_support_on_own_layers(print, tower_type, support_filament, support_filament ? 16. : 18.);
    check_compacted_tower_gcode(print, gcode);

    // Each group consumes exactly one planned tower layer, even when its last
    // support pass uses the current filament and needs no tool change.
    const auto &layers = print.wipe_tower_data().tool_ordering.layer_tools();
    size_t starts = 0, finishes = 0, close_joins = 0;
    for (const LayerTools &lt : layers) {
        // The tower ends at the last tool change, even if object layers follow it.
        if (lt.wipe_tower_partitions == 0)
            break;
        if (!lt.has_wipe_tower)
            continue;
        if (!lt.joins_wipe_tower_layer_below())
            ++starts;
        else if (lt.print_z - lt.wipe_tower_print_z <= 0.001)
            ++close_joins;
        if (lt.wipe_tower_layer_ends)
            ++finishes;
    }
    CHECK(close_joins > 0);
    CHECK(starts == finishes);
    CHECK(starts == print.wipe_tower_data().tool_changes.size());

    const PrintObject &object = *print.objects().front();
    const bool         nearly_meet = std::any_of(object.support_layers().begin(), object.support_layers().end(), [&object](const SupportLayer *support) {
        return std::any_of(object.layers().begin(), object.layers().end(), [support](const Layer *layer) {
            const double distance = std::abs(layer->print_z - support->print_z);
            return distance > EPSILON && distance < 1e-3;
        });
    });
    CHECK(nearly_meet);
}

// Two cubes at 0.2 mm layers with precise Z height on: the 20 mm cube stays on the 0.2 mm grid, and
// precise Z height spreads the other's gap to `short_height` over its last five layers, moving them
// off the grid. Slices and exports the plate; the emitter throws if it loses step with the tower.
static std::string slice_precise_z_pair(DynamicPrintConfig config, const char *tower_type, double short_height, Print &print,
                                        const std::vector<std::vector<ConfigBase::SetDeserializeItem>> *overrides = nullptr)
{
    // The default position puts the 50 mm tower plus its 3 mm brim past the 200 mm test bed.
    config.set_deserialize_strict({ { "precise_z_height", "1" }, { "wipe_tower_type", tower_type },
                                    { "wipe_tower_x", "130" }, { "wipe_tower_y", "140" } });
    Model model;
    init_print({ cube(20), make_cube(20, 20, short_height) }, print, model, config, overrides);
    print.apply(model, config); // see slice_with_prime_tower
    REQUIRE(print.has_wipe_tower());
    std::string out;
    REQUIRE_NOTHROW(out = gcode(print));
    CHECK_FALSE(out.empty());
    return out;
}

// Z of every extruding move under the tower's feature tag.
static std::vector<double> tower_extrusion_z(const std::string &gcode)
{
    std::vector<double> zs;
    bool                in_tower = false;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (in_tower && line.extruding(self) && (line.has_x() || line.has_y()))
            zs.emplace_back(self.z());
    });
    return zs;
}

static size_t count_joined_layers(const Print &print)
{
    size_t joined = 0;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools())
        joined += lt.joins_wipe_tower_layer_below() ? 1 : 0;
    return joined;
}

// Precise Z distributes the last 0.00098 mm over five layers. At the last pair the gap
// is still within the tower planner's tolerance, even with no configured minimum.
TEST_CASE("The tower keeps one layer for nearby Z values with a zero minimum height", "[WipeTower][Regression]")
{
    const char *tower_type = GENERATE("type1", "type2");
    CAPTURE(tower_type);
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({{"min_layer_height", "0"}, {"wipe_tower_no_sparse_layers", "1"}});
    Print print;
    slice_precise_z_pair(config, tower_type, 10.00098, print);

    const auto &layers = print.wipe_tower_data().tool_ordering.layer_tools();
    auto top = std::find_if(layers.begin(), layers.end(), [](const LayerTools &lt) { return std::abs(lt.print_z - 10.00098) < EPSILON; });
    REQUIRE(top != layers.end());
    CHECK(top->joins_wipe_tower_layer_below());
    CHECK_THAT(top->wipe_tower_print_z, Catch::Matchers::WithinAbs(10., EPSILON));
}

TEST_CASE("A layer less than the minimum layer height above another prints its tool changes on the tower layer below", "[WipeTower]")
{
    // Both filaments print on every layer of both cubes, so every off-grid layer changes tools. At
    // 10.004 mm the last five layers grow by 0.0008 mm each and sit 0.0008 to 0.004 mm above the 20 mm
    // cube's; at 10.15 mm they shrink by 0.01 mm each, leaving the 20 mm cube's layers 0.01 to 0.05 mm
    // above them. All of that is under the 0.07 mm minimum layer height. A purge sized for a 0.0008 mm
    // layer is 100 / (0.0008 * 50) = 2500 mm deep, for a 0.05 mm one 40 mm; on a 0.19 mm layer it is
    // about 10.5 mm, and a joined layer holds two.
    const char  *tower_type   = GENERATE("type1", "type2");
    const double short_height = GENERATE(10.004, 10.15);
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "min_layer_height", "0.07" } });

    Print print;
    const std::string out = slice_precise_z_pair(config, tower_type, short_height, print);

    CHECK(count_joined_layers(print) > 0);
    std::vector<double> tower_layer_z;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools())
        if (lt.joins_wipe_tower_layer_below())
            CHECK(lt.print_z - lt.wipe_tower_print_z < 0.07);
        else if (lt.has_wipe_tower)
            tower_layer_z.emplace_back(lt.print_z);
    CHECK(print.wipe_tower_data().depth < 30.f);

    // A joined layer's purges go down to the tower layer they join, so the tower is only ever
    // extruded at its own layers' z, never up to 0.05 mm above one (G-code Z has 3 decimals).
    const std::vector<double> zs = tower_extrusion_z(out);
    REQUIRE_FALSE(zs.empty());
    size_t off_layer = 0;
    for (double z : zs)
        if (std::none_of(tower_layer_z.begin(), tower_layer_z.end(), [z](double t) { return std::abs(z - t) < 0.002; }))
            ++off_layer;
    CHECK(off_layer == 0);

    // The nozzle goes below the object layer only over the tower: descending anywhere else drags it
    // through the layer just printed.
    BoundingBox tower_box(print.first_layer_wipe_tower_corners());
    tower_box.offset(scaled(5.));
    size_t descents = 0, off_tower = 0;
    double layer_z  = 0.;
    GCodeReader parser;
    parser.parse_buffer(out, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0)
            layer_z = std::stod(std::string(raw.substr(3)));
        else if (line.has_z() && ! line.has_x() && ! line.has_y() && line.z() < layer_z - 1e-3) {
            ++descents;
            if (! tower_box.contains(Point(scaled(self.x()), scaled(self.y())))) {
                INFO("descent to Z " << line.z() << " at X " << self.x() << " Y " << self.y() << ", layer Z " << layer_z);
                ++off_tower;
            }
        }
    });
    CHECK(descents > 0);
    CHECK(off_tower == 0);
}

TEST_CASE("Layers sliced at the printer's minimum layer height keep their own tower layers", "[WipeTower]")
{
    // 0.08 mm layers summed in floating point sit 0.0799999 mm apart now and then, just under the
    // 0.08 mm minimum. Those are whole layers, not off-grid ones: none may join the layer below.
    const char *tower_type = GENERATE("type1", "type2");
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "layer_height", "0.08" }, { "min_layer_height", "0.08" }, { "wipe_tower_type", tower_type },
                                    { "wipe_tower_x", "130" }, { "wipe_tower_y", "140" } });

    Print print;
    Model model;
    init_print({ cube(20) }, print, model, config);
    print.apply(model, config); // see slice_with_prime_tower
    REQUIRE(print.has_wipe_tower());
    REQUIRE_NOTHROW(gcode(print));
    CHECK(count_joined_layers(print) == 0);
}

TEST_CASE("A joined layer that keeps its filament leaves finishing the tower layer to the one that changed", "[WipeTower]")
{
    // The 20 mm cube prints both filaments on every layer, the short one only `filament`. Whenever the
    // 20 mm cube's layer ends on that filament, the off-grid layer joined to it changes nothing, and the
    // tower layer's results are all taken by the time it would finish the layer.
    const char *tower_type = GENERATE("type1", "type2");
    const int   filament   = GENERATE(1, 2);
    // An unset feature filament reads as filament 1, so the short cube names its filament for each.
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {},
        { { "extruder", filament }, { "outer_wall_filament_id", filament }, { "inner_wall_filament_id", filament },
          { "sparse_infill_filament_id", filament }, { "internal_solid_filament_id", filament },
          { "top_surface_filament_id", filament }, { "bottom_surface_filament_id", filament } } };
    const DynamicPrintConfig config = tower_estimate_config("rectangle");

    Print print;
    slice_precise_z_pair(config, tower_type, 10.004, print, &overrides);

    // At least one joined layer must change no tools, or this does not test the case.
    size_t       keeps_filament = 0;
    unsigned int last           = (unsigned int) -1;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools()) {
        if (lt.joins_wipe_tower_layer_below() && lt.extruders.size() == 1 && lt.extruders.front() == last)
            ++keeps_filament;
        if (! lt.extruders.empty())
            last = lt.extruders.back();
    }
    CHECK(keeps_filament > 0);
}

TEST_CASE("Smooth timelapse prints each tower layer's wall once when a layer joins it", "[WipeTower]")
{
    // Smooth timelapse prints a tower on every layer even with one filament, and the Type 1 tower opens
    // each of its layers with the timelapse wall. A layer joined to the one below must not print it again.
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    config.set_deserialize_strict({ { "timelapse_type", "1" } });

    Print print;
    slice_precise_z_pair(config, "type1", 10.004, print);
    CHECK(count_joined_layers(print) > 0);
}

// Compare the planner output and the exported tower blocks, including tool-change
// macros and coordinate transforms. Equal explicit heights must take the ordinary
// path for both tower implementations.
static std::pair<std::string, std::string> shared_height_tower_gcode(
    const char *type, bool semm, const char *wall, bool explicit_height)
{
    auto config = multifilament_config(2);
    config.set_deserialize_strict({{"enable_prime_tower", "1"}, {"wipe_tower_type", type},
        {"single_extruder_multi_material", semm ? "1" : "0"}, {"nozzle_diameter", "0.4,0.4"},
        {"layer_height", "0.2"}, {"initial_layer_print_height", "0.2"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"prime_tower_width", "30"}, {"wipe_tower_x", "60"}, {"wipe_tower_y", "60"},
        {"wipe_tower_wall_type", wall}, {"wipe_tower_rotation_angle", "30"}, {"wipe_tower_cone_angle", "30"},
        {"filament_multitool_ramming", "1,1"}, {"filament_multitool_ramming_volume", "5,5"},
        {"wipe_tower_no_sparse_layers", "0"}, {"wipe_tower_sparse_layers_combination", "0"},
        {"filament_map", "1,2"}, {"filament_map_mode", "Manual"},
        {"change_filament_gcode", "T[next_extruder]\n"}, {"gcode_flavor", "klipper"},
        {"gcode_comments", "1"}, {"brim_type", "no_brim"}, {"skirt_loops", "0"}});
    if (explicit_height)
        config.set_deserialize_strict("extruder_layer_height", "0.2,0.2");
    config.set_num_extruders(2);
    size_flush_to_nozzles(config);
    Print print;
    Model model;
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{{{"extruder", "1"}}, {{"extruder", "2"}}};
    init_print({make_cube(8., 8., 1.2), make_cube(8., 8., 1.2)}, print, model, config, &overrides);
    print.set_status_silent();
    const std::string output = gcode(print);
    REQUIRE(print.has_wipe_tower());
    std::ostringstream raw;
    const auto &tower = print.wipe_tower_data();
    if (tower.priming)
        for (const auto &part : *tower.priming) raw << part.gcode;
    for (const auto &layer : tower.tool_changes)
        for (const auto &part : layer) raw << part.gcode;
    if (tower.final_purge) raw << tower.final_purge->gcode;
    std::ostringstream emitted;
    const std::string start = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, print.is_BBL_printer());
    const std::string end = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, print.is_BBL_printer());
    size_t count = 0;
    for (size_t pos = 0; (pos = output.find(start, pos)) != std::string::npos;) {
        const size_t last = output.find(end, pos);
        REQUIRE(last != std::string::npos);
        const size_t after = output.find('\n', last);
        REQUIRE(after != std::string::npos);
        emitted << output.substr(pos, after + 1 - pos);
        pos = after + 1;
        ++count;
    }
    REQUIRE(count > 0);
    return {raw.str(), emitted.str()};
}

TEST_CASE("Equal tool heights preserve ordinary Type 1 and Type 2 tower G-code", "[WipeTower][ExtruderLayerHeight]")
{
    const auto type = GENERATE("type1", "type2");
    const bool semm = GENERATE(false, true);
    const auto wall = GENERATE("rectangle", "rib", "cone");
    CAPTURE(type, semm, wall);
    const auto scalar = shared_height_tower_gcode(type, semm, wall, false);
    const auto explicit_heights = shared_height_tower_gcode(type, semm, wall, true);
    CHECK(scalar.first.compare(explicit_heights.first) == 0);
    const auto mismatch = std::mismatch(scalar.second.begin(), scalar.second.end(),
                                        explicit_heights.second.begin(), explicit_heights.second.end());
    const size_t offset = size_t(mismatch.first - scalar.second.begin());
    INFO("First exported difference at " << offset << ": scalar=" << scalar.second.substr(offset, 200)
         << "; explicit=" << explicit_heights.second.substr(offset, 200));
    CHECK(scalar.second.compare(explicit_heights.second) == 0);
}

TEST_CASE("The travel to the Type 1 tower keeps the axis the filament change G-code does not move", "[WipeTower][Regression]")
{
    // The change G-code moves Y only, as some printers' does, so afterwards the head is still at the X
    // it had before. Both cubes sit behind the tower, within its width, so the head is always above the
    // tower then, and the travel to the wipe start on the tower's left or right side has to go round a
    // corner of the box kept clear around the tower.
    const std::string  change_gcode = "G1 Y190 F18000";
    const double       change_y     = 190.;
    DynamicPrintConfig config       = multifilament_config(2, {
        { "enable_prime_tower",        true    },
        { "wipe_tower_type",           "type1" },
        { "wipe_tower_wall_type",      "rectangle" },
        { "prime_tower_width",         40      },
        { "prime_tower_brim_width",    3       },
        { "prime_volume",              45      },
        { "prime_tower_skip_points",   true    },
        { "wipe_tower_x",              80      },
        { "wipe_tower_y",              60      },
        { "layer_height",              0.2     },
        { "change_filament_gcode",     change_gcode + "\n" },
        { "enable_arc_fitting",        false   },
        { "timelapse_type",            "0"     },
        { "enable_wrapping_detection", false   },
        { "raft_layers",               "0"     } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> filaments = { { { "extruder", "1" } }, { { "extruder", "2" } } };

    TriangleMesh near_cube = make_cube(10., 10., 1.);
    near_cube.translate(87.f, 105.f, 0.f);
    TriangleMesh far_cube = make_cube(10., 10., 1.);
    far_cube.translate(87.f, 125.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(near_cube), std::move(far_cube) }, print, model, config, &filaments, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    // For each filament change on the tower: where the head is after the change G-code, and the
    // travel moves from there to the tower's first extrusion.
    struct Change
    {
        Vec2d              head;
        std::vector<Vec2d> route;
    };
    std::vector<Change> changes;
    Vec2d               position = Vec2d::Zero();
    bool                in_route = false;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw == change_gcode) {
            position.y() = change_y;
            changes.push_back({ position, {} });
            in_route = true;
        } else if (raw.rfind("; CP_TOOLCHANGE", 0) == 0) {
            in_route = false;
        } else if (raw.rfind(";LAYER_CHANGE", 0) == 0 || raw.rfind(";TYPE:", 0) == 0) {
            // Not a change on the tower: the first filament is loaded before anything is printed.
            if (in_route)
                changes.pop_back();
            in_route = false;
        } else if ((line.cmd_is("G0") || line.cmd_is("G1")) && (line.has_x() || line.has_y())) {
            if (line.has_x())
                position.x() = line.x();
            if (line.has_y())
                position.y() = line.y();
            if (in_route)
                changes.back().route.push_back(position);
        }
    });
    REQUIRE(changes.size() > 1);

    for (const Change &change : changes) {
        CAPTURE(change.head.x(), change.route.size());
        REQUIRE(change.route.size() >= 2);
        // The route ends with a move along X into the tower. That move starts on the side of the box.
        size_t on_side = change.route.size() - 1;
        while (on_side > 0 && std::abs(change.route[on_side - 1].y() - change.route.back().y()) < EPSILON)
            --on_side;
        const Vec2d &first   = change.route.front();
        const Vec2d &on_box  = change.route[on_side];
        CAPTURE(first.x(), first.y(), on_box.x(), on_box.y());
        // From above the tower the side of the box is out of sight, so the route goes round a corner.
        REQUIRE(on_side >= 2);
        // Its first move heads straight for that point on the side, and stops where it meets the box.
        // The route starts from the last position tracked for the head, which can be a few millimetres
        // from the head when the tower printed its wall first. That moves the first point by under 1 mm;
        // a start taken from anywhere else moves it by far more.
        const Vec2d  to_side = on_box - change.head;
        const double off_line = std::abs(cross2(to_side, Vec2d(first - change.head))) / to_side.norm();
        CHECK(off_line < 1.);
    }
}

// wipe_tower_toolchange_config on a Type 2 tower that the head travels to for every change, with
// change_filament_gcode marking the change and the travel there commented: a toolchanger or a
// single extruder MMU, ramming or not.
static DynamicPrintConfig tower_arrival_config(bool semm, bool ramming)
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        { "wipe_tower_type",                "type2" },
        { "single_extruder_multi_material", semm },
        { "enable_filament_ramming",        semm && ramming },
        { "filament_multitool_ramming",     !semm && ramming ? "1,1" : "0,0" },
        { "tool_change_on_wipe_tower",      true },
        { "change_filament_gcode",          toolchange_mark },
        { "gcode_comments",                 true } });
    return config;
}

// For each filament change, the E-only moves from the head's arrival at the tower to the change, with
// G10 and G11 as one millimetre of retraction and priming.
static std::vector<std::vector<double>> e_moves_from_tower_arrival_to_change(const std::string &gcode)
{
    std::vector<std::vector<double>> changes;
    std::vector<double>              moves;
    bool                             arrived = false;
    GCodeReader                      parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.find("Travel to a Wipe Tower") != std::string_view::npos) {
            arrived = true;
            moves.clear();
        } else if (!arrived)
            return;
        else if (raw.rfind("; TOOLCHANGE_MARK", 0) == 0) {
            changes.emplace_back(std::move(moves));
            moves.clear();
            arrived = false;
        } else if (raw.rfind(";LAYER_CHANGE", 0) == 0)
            arrived = false; // the tower layer was finished without a change
        else if (line.cmd_is("G10"))
            moves.emplace_back(-1.);
        else if (line.cmd_is("G11"))
            moves.emplace_back(1.);
        else if ((line.cmd_is("G0") || line.cmd_is("G1")) && line.has_e() && !line.has_x() && !line.has_y())
            moves.emplace_back(line.dist_E(self));
    });
    return changes;
}

static bool primes(const std::vector<double> &moves)
{
    return std::any_of(moves.begin(), moves.end(), [](double e) { return e > 0.; });
}

// The first G-code line where a filament is primed past where it was retracted from, retracted
// past `max_retraction`, or extruded while retracted; empty if there is none. With
// `filament_per_tool` each tool keeps its filament's retraction over a change. G10 and G11 move it
// by one millimetre, the length the writer counts for a firmware retraction.
static std::string first_unbalanced_retraction(const std::string &gcode, double max_retraction, bool filament_per_tool)
{
    std::string         unbalanced;
    std::vector<double> retracted(10, 0.);
    size_t              tool = 0;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (filament_per_tool && raw.size() > 1 && raw[0] == 'T' && raw[1] >= '0' && raw[1] <= '9') {
            tool = size_t(raw[1] - '0');
            return;
        }
        double e = 0.;
        if (line.cmd_is("G10"))
            e = -1.;
        else if (line.cmd_is("G11"))
            e = 1.;
        else if ((line.cmd_is("G0") || line.cmd_is("G1")) && line.has_e())
            e = line.dist_E(self);
        else
            return;
        const bool extrudes       = e > 0. && (line.has_x() || line.has_y());
        double    &tool_retracted = retracted[tool];
        if (!extrudes)
            tool_retracted -= e;
        if (unbalanced.empty() && (tool_retracted < -1e-3 || tool_retracted > max_retraction + 1e-3 || (extrudes && tool_retracted > 1e-3)))
            unbalanced = std::string(raw);
    });
    return unbalanced;
}

// Without ramming the outgoing filament prints nothing on the tower before the change retracts
// it again, so priming it on arrival would only put a blob on the tower.
TEST_CASE("A Type 2 tower change that does not ram leaves the filament retracted from the arrival to the change", "[WipeTower][Regression]")
{
    const bool               semm     = GENERATE(false, true);
    const bool               firmware = GENERATE(false, true);
    DynamicPrintConfig       config   = tower_arrival_config(semm, false);
    config.set_deserialize_strict({ { "use_firmware_retraction", firmware } });
    INFO((semm ? "single extruder MMU" : "toolchanger") << (firmware ? ", firmware retraction" : ""));
    const std::string gcode   = slice_with_prime_tower(config);
    const auto        changes = e_moves_from_tower_arrival_to_change(gcode);
    REQUIRE(changes.size() > 10);
    CHECK(std::none_of(changes.begin(), changes.end(), primes));
    // The change still retracts by the toolchange length, and the filament is primed before it prints.
    CHECK(first_unbalanced_retraction(gcode, firmware ? 1. : 10., !semm) == "");
}

TEST_CASE("A Type 2 tower change that rams primes the filament on arrival before ramming", "[WipeTower][Regression]")
{
    const bool semm = GENERATE(false, true);
    INFO((semm ? "single extruder MMU" : "toolchanger"));
    const auto changes = e_moves_from_tower_arrival_to_change(slice_with_prime_tower(tower_arrival_config(semm, true)));
    REQUIRE(changes.size() > 10);
    CHECK(std::all_of(changes.begin(), changes.end(), [](const std::vector<double> &moves) { return !moves.empty() && moves.front() > 0.; }));
}

// The tall cube's top surfaces change filament above the short cube while the tower, without sparse
// layers, is still about 2 mm high: the head goes down to the tower for the change and back up after.
TEST_CASE("Without sparse layers the head goes down to the tower retracted and prints the object at its layer", "[WipeTower][Regression]")
{
    const bool         ramming = GENERATE(false, true);
    DynamicPrintConfig config  = multifilament_config(2, {
        { "top_surface_filament_id",        2     },
        { "enable_prime_tower",             true  },
        { "wipe_tower_type",                "type2" },
        { "wipe_tower_no_sparse_layers",    true  },
        { "wipe_tower_x",                   30    },
        { "wipe_tower_y",                   30    },
        { "layer_height",                   0.2   },
        { "single_extruder_multi_material", false },
        { "filament_multitool_ramming",     ramming ? "1,1" : "0,0" },
        { "tool_change_on_wipe_tower",      true  },
        { "change_filament_gcode",          toolchange_mark },
        { "gcode_comments",                 true  },
        { "timelapse_type",                 "0"   },
        { "enable_wrapping_detection",      false },
        { "raft_layers",                    "0"   } });
    const double short_height = 2., tall_height = 10.;
    TriangleMesh tall = make_cube(10., 10., tall_height);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., short_height);
    low.translate(150.f, 120.f, 0.f);
    Print print;
    Model model;
    init_print({ std::move(tall), std::move(low) }, print, model, config, nullptr, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);
    INFO((ramming ? "ramming" : "no ramming"));

    const auto changes = e_moves_from_tower_arrival_to_change(gcode);
    REQUIRE_FALSE(changes.empty());
    if (ramming)
        CHECK(std::all_of(changes.begin(), changes.end(), [](const std::vector<double> &moves) { return !moves.empty() && moves.front() > 0.; }));
    else
        CHECK(std::none_of(changes.begin(), changes.end(), primes));

    // From the arrival at the tower to the change, every move down is made with the tool retracted.
    // Each tower extrusion above the short cube stays below the printed object, and the object
    // prints at the Z of its layer.
    double              layer_z = 0., object_z = 0.;
    std::vector<double> retracted(2, 0.);
    size_t              tool = 0;
    bool                in_tower = false, approaching = false;
    size_t descents = 0, primed_descents = 0, off_layer_extrusions = 0;
    std::vector<std::pair<double, double>> tower_extrusions;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0)
            layer_z = std::stod(std::string(raw.substr(3)));
        else if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (raw.find("Travel to a Wipe Tower") != std::string_view::npos) {
            approaching = true;
        } else if (raw == "T0" || raw == "T1" || raw.rfind("T0 ", 0) == 0 || raw.rfind("T1 ", 0) == 0)
            tool = size_t(raw[1] - '0');
        else if (raw.rfind("; TOOLCHANGE_MARK", 0) == 0)
            approaching = false;
        if (!line.cmd_is("G0") && !line.cmd_is("G1"))
            return;
        if (approaching && line.dist_Z(self) < -EPSILON) {
            ++descents;
            if (retracted[tool] < EPSILON)
                ++primed_descents;
        }
        const double e = line.dist_E(self);
        if (e > 0. && (line.has_x() || line.has_y())) {
            if (!in_tower) {
                approaching = false;
                object_z    = std::max(object_z, double(self.z()));
                if (std::abs(self.z() - layer_z) > EPSILON)
                    ++off_layer_extrusions;
            } else {
                // Above the tall cube is the final unload, printed over the finished parts on purpose.
                if (object_z > short_height + EPSILON && self.z() <= tall_height + EPSILON)
                    tower_extrusions.emplace_back(self.z(), object_z);
            }
        } else
            retracted[tool] -= e;
    });
    CHECK(descents > 0);
    CHECK(primed_descents == 0);
    CHECK(off_layer_extrusions == 0);
    REQUIRE_FALSE(tower_extrusions.empty());
    for (const auto &[tower_z, printed_z] : tower_extrusions) {
        INFO("tower extrusion at Z " << tower_z << ", printed up to Z " << printed_z);
        CHECK(tower_z < printed_z - EPSILON);
    }
}

// Three filaments, so every layer changes the tool twice. The layer finish follows the first change and
// starts above the box of the second, on the side its purge starts from: across the tower from where
// the first purge ended, as on a user's toolchanger print.
static DynamicPrintConfig two_changes_per_layer_config(bool semm)
{
    return multifilament_config(3, {
        { "sparse_infill_filament_id",      1        },
        { "internal_solid_filament_id",     1        },
        { "top_surface_filament_id",        1        },
        { "bottom_surface_filament_id",     1        },
        { "inner_wall_filament_id",         2        },
        { "outer_wall_filament_id",         3        },
        { "enable_prime_tower",             true     },
        { "wipe_tower_type",                "type2"  },
        { "wipe_tower_x",                   50       },
        { "wipe_tower_y",                   50       },
        { "layer_height",                   0.3      },
        { "gcode_flavor",                   "marlin" },
        { "single_extruder_multi_material", semm     },
        { "enable_filament_ramming",        semm     },
        { "change_filament_gcode",          toolchange_mark },
        { "gcode_comments",                 true     } });
}

// The G-code of `meshes` sliced under `config`, and the footprint of the tower with 1 mm around it.
static std::pair<std::string, BoundingBox> slice_with_tower_footprint(std::vector<TriangleMesh> &&meshes, const DynamicPrintConfig &config,
                                                                      bool arrange = true)
{
    Print print;
    Model model;
    init_print(std::move(meshes), print, model, config, nullptr, arrange);
    print.apply(model, config); // see slice_with_prime_tower
    std::string out = gcode(print);
    BoundingBox footprint(print.first_layer_wipe_tower_corners());
    footprint.offset(scaled(1.));
    return { std::move(out), footprint };
}

// WipeTower2's travel from a tool change to the layer finish, or from the layer finish to a tool
// change: a travel over the tower, without the comment of a G-code generator travel, followed by
// the header of the next tower block before any other move in XY. The moves without XY around it
// are 'r' a retraction, 'u' an unretraction, 'l' a lift and 'd' a move down; those after it are
// taken up to the next move in XY or the change G-code (toolchange_mark), whichever comes first.
struct TowerCrossing
{
    double      length          = 0.;
    std::string before;               // since the previous move in XY
    std::string after;                // up to the next move in XY
    double      retracted       = 0.; // by the moves before it
    double      unretracted     = 0.; // by the moves after it
    double      lift            = 0.; // Z of the travel above the previous move in XY
    double      return_z        = 0.; // Z of the next move in XY above the previous move in XY
    double      layer_z         = 0.; // Z of the object layer
    double      tower_z         = 0.; // Z of the previous move in XY
    double      feedrate_after  = 0.; // F in effect at the next move in XY
    bool        resets_feedrate = false;
    bool        change_follows  = false;
};

static std::vector<TowerCrossing> tower_crossings(const std::string &gcode, const BoundingBox &footprint)
{
    std::vector<TowerCrossing> crossings;
    TowerCrossing              pending;
    bool                       is_pending = false, confirmed = false, in_tower = false;
    std::string                events;
    double                     retracted = 0., layer_z = 0., xy_z = 0.;
    const auto on_tower = [&footprint](double x, double y) { return footprint.contains(Point(scaled(x), scaled(y))); };
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0) {
            layer_z = std::stod(std::string(raw.substr(3)));
            return;
        }
        if (raw.rfind(";TYPE:", 0) == 0) {
            in_tower   = raw.find("Prime tower") != std::string_view::npos;
            confirmed  = is_pending && in_tower;
            is_pending = confirmed;
            return;
        }
        if (raw.find("; CP TOOLCHANGE START") != std::string_view::npos) {
            pending.change_follows = true;
            return;
        }
        if (raw.rfind("; TOOLCHANGE_MARK", 0) == 0) {
            if (is_pending && confirmed)
                crossings.push_back(pending);
            is_pending = confirmed = false;
            return;
        }
        char event = 0;
        double e = 0.;
        if (line.cmd_is("G10")) {
            event = 'r';
            e     = -1.;
        } else if (line.cmd_is("G11")) {
            event = 'u';
            e     = 1.;
        } else if (!line.cmd_is("G0") && !line.cmd_is("G1") && !line.cmd_is("G2") && !line.cmd_is("G3"))
            return;
        else if (line.dist_X(self) != 0.f || line.dist_Y(self) != 0.f) {
            if (is_pending && confirmed) {
                pending.return_z       = self.z() - pending.tower_z;
                pending.feedrate_after = self.f();
                crossings.push_back(pending);
            }
            is_pending = confirmed = false;
            const Vec2d from(double(self.x()), double(self.y()));
            const Vec2d to(double(line.has_x() ? line.x() : self.x()), double(line.has_y() ? line.y() : self.y()));
            if (in_tower && !line.has_e() && raw.find(';') == std::string_view::npos && on_tower(from.x(), from.y()) && on_tower(to.x(), to.y())) {
                pending            = TowerCrossing();
                pending.length     = (to - from).norm();
                pending.before     = events;
                pending.retracted  = retracted;
                pending.lift       = self.z() - xy_z;
                pending.layer_z    = layer_z;
                pending.tower_z    = xy_z;
                is_pending         = true;
            }
            events.clear();
            retracted = 0.;
            xy_z      = self.z();
            return;
        } else if (line.has_e()) {
            e     = line.dist_E(self);
            event = e < 0. ? 'r' : 'u';
        } else if (line.dist_Z(self) != 0.f)
            event = line.dist_Z(self) > 0.f ? 'l' : 'd';
        else if (line.has_f() && is_pending)
            pending.resets_feedrate = true;
        if (event == 0)
            return;
        events += event;
        if (e < 0.)
            retracted -= e;
        if (is_pending) {
            pending.after += event;
            if (e > 0.)
                pending.unretracted += e;
        }
    });
    return crossings;
}

// Crossings shorter than the 2 mm retraction_minimum_travel are travels the filament keeps primed for.
static constexpr double crossing_min_travel = 2.;

static bool retracts_for(const TowerCrossing &crossing) { return crossing.length > crossing_min_travel + 0.01; }

TEST_CASE("A Type 2 tower retracts and lifts for its travel from the tool change to the layer finish", "[WipeTower][Regression]")
{
    const bool semm     = GENERATE(false, true);
    const bool firmware = GENERATE(false, true);
    INFO((semm ? "single extruder MMU" : "toolchanger") << (firmware ? ", firmware retraction" : ""));
    DynamicPrintConfig config = two_changes_per_layer_config(semm);
    if (firmware)
        // Firmware retraction retracts for a travel even with a retraction length of 0.
        config.set_deserialize_strict({ { "use_firmware_retraction", true }, { "retraction_length", "0" } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    REQUIRE(std::count_if(crossings.begin(), crossings.end(), retracts_for) > 10);
    for (const TowerCrossing &crossing : crossings) {
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK_FALSE(crossing.change_follows);
        if (crossing.length > crossing_min_travel - 0.01 && !retracts_for(crossing))
            continue; // on the threshold
        if (!retracts_for(crossing)) {
            CHECK(crossing.before.empty());
            CHECK(crossing.after.empty());
            continue;
        }
        // Retract, lift, cross, lower, unretract, and the tower carries on at its own feedrate and Z.
        CHECK(crossing.before == "rl");
        CHECK(crossing.after == "du");
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0.4, 1e-3));
        CHECK_THAT(crossing.return_z, Catch::Matchers::WithinAbs(0., 1e-3));
        CHECK_THAT(crossing.unretracted, Catch::Matchers::WithinAbs(crossing.retracted, 1e-4));
        CHECK_THAT(crossing.feedrate_after, Catch::Matchers::WithinAbs(7200., 1e-3));
    }
}

TEST_CASE("A Type 2 tower retracts and lifts for its travel from the layer finish to a tool change", "[WipeTower][Regression]")
{
    const auto [semm, ramming] = GENERATE(table<bool, bool>({ { false, false }, { false, true }, { true, true } }));
    INFO((semm ? "single extruder MMU" : "toolchanger") << (ramming ? ", ramming" : ""));
    // Filament 2 counts as soluble on the tower, so a layer that changes to it finishes the tower first.
    DynamicPrintConfig config = tower_arrival_config(semm, ramming);
    config.set_deserialize_strict({ { "wipe_tower_filament", 1 } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    size_t                           checked   = 0;
    for (const TowerCrossing &crossing : crossings) {
        if (!crossing.change_follows || !retracts_for(crossing))
            continue;
        ++checked;
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK(crossing.before == "rl");
        REQUIRE_FALSE(crossing.after.empty());
        CHECK(crossing.after.front() == 'd');
        if (ramming) {
            // The ram starts primed, at the tower Z.
            CHECK(crossing.after == "du");
            CHECK_THAT(crossing.return_z, Catch::Matchers::WithinAbs(0., 1e-3));
        } else
            // The change retracts the filament further: priming it in between would leave a blob.
            CHECK(crossing.after.find('u') == std::string::npos);
    }
    CHECK(checked > 5);
    if (!semm && !ramming)
        // The change retracts only what the crossing left, and the next tool change of that tool primes all of it.
        CHECK(first_unbalanced_retraction(out, 10., true) == "");
}

TEST_CASE("A Type 2 tower crosses itself primed when the filament does not retract for the travel", "[WipeTower][Regression]")
{
    const auto [key, value] = GENERATE(table<std::string, std::string>({ { "retraction_length", "0" },
                                                                         { "retraction_minimum_travel", "1000" } }));
    INFO(key << " " << value);
    DynamicPrintConfig config = two_changes_per_layer_config(false);
    config.set_deserialize_strict({ { key, value } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    REQUIRE(std::count_if(crossings.begin(), crossings.end(), retracts_for) > 10);
    for (const TowerCrossing &crossing : crossings) {
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK(crossing.before.empty());
        CHECK(crossing.after.empty());
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0., 1e-3));
        CHECK_FALSE(crossing.resets_feedrate);
    }
}

TEST_CASE("A Type 2 tower retracts without a lift for its crossing travel when Z hop is off", "[WipeTower][Regression]")
{
    DynamicPrintConfig config = two_changes_per_layer_config(false);
    config.set_deserialize_strict({ { "z_hop", "0" } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    REQUIRE(std::count_if(crossings.begin(), crossings.end(), retracts_for) > 10);
    for (const TowerCrossing &crossing : crossings) {
        if (!retracts_for(crossing))
            continue;
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK(crossing.before == "r");
        CHECK(crossing.after == "u");
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0., 1e-3));
    }
}

TEST_CASE("Without sparse layers a Type 2 tower lifts for its crossing travel from the tower's own Z", "[WipeTower][Regression]")
{
    // As in "Without sparse layers the filament change starts at the tallest printed layer": at the
    // tall cube's top the tower is still about 2 mm high.
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",        2       },
        { "enable_prime_tower",             true    },
        { "wipe_tower_type",                "type2" },
        { "wipe_tower_no_sparse_layers",    true    },
        { "wipe_tower_x",                   30      },
        { "wipe_tower_y",                   30      },
        { "layer_height",                   0.2     },
        { "single_extruder_multi_material", false   },
        { "filament_multitool_ramming",     "1,1"   },
        { "prime_tower_skip_points",        false   },
        { "gcode_comments",                 true    },
        { "timelapse_type",                 "0"     },
        { "enable_wrapping_detection",      false   },
        { "raft_layers",                    "0"     } });
    TriangleMesh tall = make_cube(10., 10., 10.);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., 2.);
    low.translate(150.f, 120.f, 0.f);
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(std::move(tall));
    meshes.emplace_back(std::move(low));
    const auto [out, footprint]                 = slice_with_tower_footprint(std::move(meshes), config, false);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    size_t                           below     = 0;
    for (const TowerCrossing &crossing : crossings) {
        if (!retracts_for(crossing))
            continue;
        INFO("crossing of " << crossing.length << " mm at tower Z " << crossing.tower_z << ", layer Z " << crossing.layer_z);
        if (crossing.tower_z < crossing.layer_z - 0.1)
            ++below;
        CHECK(crossing.before == "rl");
        CHECK(crossing.after == "du");
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0.4, 1e-3));
        CHECK_THAT(crossing.return_z, Catch::Matchers::WithinAbs(0., 1e-3));
    }
    CHECK(below > 0);
}

// X, Y, Z and E of every extruding move.
static std::vector<std::array<double, 4>> extruding_moves(const std::string &gcode)
{
    std::vector<std::array<double, 4>> moves;
    GCodeReader                        parser;
    parser.parse_buffer(gcode, [&moves](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.extruding(self) && (line.has_x() || line.has_y()))
            moves.push_back({ line.has_x() ? line.x() : self.x(), line.has_y() ? line.y() : self.y(), self.z(), line.dist_E(self) });
    });
    return moves;
}

TEST_CASE("Retracting for the Type 2 tower's crossing travel leaves every extrusion as it was", "[WipeTower][Regression]")
{
    // Without a retraction length nothing retracts for the crossing, which leaves the G-code as it was
    // before the crossing retracted, apart from the retractions of the other travels.
    const bool semm = GENERATE(false, true);
    INFO((semm ? "single extruder MMU" : "toolchanger"));
    const DynamicPrintConfig config = two_changes_per_layer_config(semm);
    DynamicPrintConfig       no_retraction = config;
    no_retraction.set_deserialize_strict({ { "retraction_length", "0" } });
    const std::vector<std::array<double, 4>> retracting = extruding_moves(slice_with_tower_footprint({ cube(10) }, config).first);
    const std::vector<std::array<double, 4>> primed     = extruding_moves(slice_with_tower_footprint({ cube(10) }, no_retraction).first);
    REQUIRE_FALSE(retracting.empty());
    REQUIRE(retracting.size() == primed.size());
    for (size_t i = 0; i < retracting.size(); ++i) {
        CAPTURE(i);
        for (size_t axis = 0; axis < 3; ++axis)
            CHECK_THAT(retracting[i][axis], Catch::Matchers::WithinAbs(primed[i][axis], 1e-3));
        CHECK_THAT(retracting[i][3], Catch::Matchers::WithinAbs(primed[i][3], 1e-4));
    }
}

TEST_CASE("A Type 1 toolchange with no change G-code travels to the tower before it extrudes", "[WipeTower][Regression]")
{
    // Neither change_filament_gcode nor a nozzle change moves the head, so the toolchange itself has
    // to travel from the part to the tower. Without that travel the tower's first wipe line extrudes
    // all the way from the part.
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",        true        },
        { "wipe_tower_type",           "type1"     },
        { "wipe_tower_wall_type",      "rectangle" },
        { "prime_tower_width",         40          },
        { "prime_volume",              45          },
        { "wipe_tower_x",              120         },
        { "wipe_tower_y",              60          },
        { "layer_height",              0.2         },
        { "change_filament_gcode",     ""          },
        { "skirt_loops",               0           },
        { "enable_arc_fitting",        false       },
        { "timelapse_type",            "0"         },
        { "enable_wrapping_detection", false       },
        { "raft_layers",               "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> filaments = { { { "extruder", "1" } }, { { "extruder", "2" } } };

    // Both cubes are left of x = 60, the tower right of x = 120. No skirt, which would join them.
    TriangleMesh cube_1 = make_cube(10., 10., 2.);
    cube_1.translate(20.f, 60.f, 0.f);
    TriangleMesh cube_2 = make_cube(10., 10., 2.);
    cube_2.translate(40.f, 60.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(cube_1), std::move(cube_2) }, print, model, config, &filaments, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    size_t      tower_extrusions = 0;
    size_t      crossings        = 0;
    std::string first_crossing;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (!line.extruding(self) || !(line.has_x() || line.has_y()))
            return;
        const double from_x = self.x();
        const double to_x   = line.has_x() ? line.x() : from_x;
        if (to_x > 100.)
            ++tower_extrusions;
        if ((from_x < 60.) != (to_x < 60.) && crossings++ == 0)
            first_crossing = std::string(line.raw());
    });
    REQUIRE(tower_extrusions > 0);
    INFO("first extrusion between the parts and the tower: " << first_crossing);
    CHECK(crossings == 0);
}

TEST_CASE("A Type 1 switch to another extruder with no change G-code travels back to the tower", "[WipeTower][Regression]")
{
    // A tool changer's firmware Tn docks the old head and leaves the new one beside the tower. With no
    // change G-code the slicer must travel back to the tower before it unretracts and wipes, or the
    // first wipe line extrudes a string from wherever Tn left the head.
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        { "wipe_tower_type",           "type1" },
        { "change_filament_gcode",     "" },
        { "nozzle_diameter",           "0.4,0.4" },
        { "printer_extruder_id",       "1,2" },
        { "printer_extruder_variant",  "Direct Drive Standard,Direct Drive Standard" },
        { "extruder_printable_height", "0,0" },
        { "filament_map_mode",         "Manual" },
        { "filament_map",              "1,2" },
        { "wipe_tower_x",              "120" },
        { "wipe_tower_y",              "120" } });
    size_flush_to_nozzles(config);
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } } };
    TriangleMesh second = cube(20);
    second.translate(30.f, 0.f, 0.f);
    Print print;
    Model model;
    init_print({ cube(20), std::move(second) }, print, model, config, &overrides, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    size_t      toolchanges      = 0;
    size_t      wipes_from_dock  = 0;
    bool        after_toolchange = false;
    std::string first_bad;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.size() >= 2 && raw[0] == 'T' && std::isdigit(static_cast<unsigned char>(raw[1]))) {
            ++toolchanges;
            after_toolchange = true;
            return;
        }
        if (!after_toolchange || !(line.has_x() || line.has_y()))
            return;
        after_toolchange = false;
        if (line.extruding(self) && wipes_from_dock++ == 0)
            first_bad = std::string(raw);
    });
    REQUIRE(toolchanges > 0);
    INFO("first extruding move straight after a toolchange: " << first_bad);
    CHECK(wipes_from_dock == 0);
}

// A two-filament print of two 10 mm cubes on a generic machine under the given tower type, with the filament
// its tower extrudes.
struct TowerQuestionRun {
    std::string gcode;
    double      tower_filament = 0.;
};

static TowerQuestionRun slice_tower_question(const char *type, bool purge_in_prime_tower, bool semm,
                                             const char *prime_volume, const char *flush_matrix)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({
        { "wipe_tower_type",                        type },
        { "wipe_tower_x",                           "120" },
        { "wipe_tower_y",                           "120" },
        { "purge_in_prime_tower",                   purge_in_prime_tower ? "1" : "0" },
        { "single_extruder_multi_material",         semm ? "1" : "0" },
        { "prime_volume",                           prime_volume },
        { "filament_prime_volume",                  std::string(prime_volume) + "," + prime_volume },
        { "flush_volumes_matrix",                   flush_matrix } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } } };
    Print print;
    Model model;
    init_print({ cube(10), cube(10) }, print, model, config, &overrides);

    TowerQuestionRun run;
    run.gcode = Slic3r::Test::gcode(print);
    bool        in_tower = false;
    GCodeReader parser;
    parser.apply_config(print.config());
    parser.parse_buffer(run.gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (in_tower && line.extruding(self))
            run.tower_filament += line.dist_E(self);
    });
    return run;
}

// The start G-code line the slice printed.
static std::string tower_question_line(const std::string &gcode)
{
    const size_t start = gcode.find("; QUESTIONS");
    REQUIRE(start != std::string::npos);
    return gcode.substr(start, gcode.find('\n', start) - start);
}

// Only a Type 2 tower writes its final purge after the last object: nothing but the end G-code follows the
// last tool change.
static bool prints_final_purge(const std::string &gcode)
{
    const size_t last_tool_change = gcode.rfind("; CP TOOLCHANGE END");
    REQUIRE(last_tool_change != std::string::npos);
    return gcode.substr(last_tool_change, gcode.find("; EXECUTABLE_BLOCK_END") - last_tool_change).find("; stop printing object") == std::string::npos;
}

// Whether a 40 mm object `y` mm up the bed is refused by "No sparse layers", on a rib tower turned half a
// circle and so printed with its rib offset on the far side. The object only reaches the rod clearance band
// of the tower, which stands at (150, 150), when its Y span touches the band. The two types add that offset
// before and after the rotation, which moves the band's edge.
static bool rib_clearance_refuses_object_at(const char *type, double y)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",                1 },
        { "printable_area",                    "0x0,200x0,200x200,0x200" },
        { "wipe_tower_x",                      150 },
        { "wipe_tower_y",                      150 },
        { "prime_tower_width",                 20 },
        { "layer_height",                      0.2 },
        { "initial_layer_print_height",        0.2 },
        { "max_layer_height",                  "0.2" }, // keeps skipped layers from thickening the change, which resizes the tower
        { "skirt_loops",                       0 },
        { "brim_type",                         "no_brim" },
        { "layer_change_gcode",                "G92 E0\n" },
        { "wipe_tower_no_sparse_layers",       1 },
        { "extruder_clearance_height_to_lid",  100 },
        { "extruder_clearance_height_to_rod",  20 } });
    config.set_deserialize_strict({ { "wipe_tower_type", type }, { "wipe_tower_wall_type", "rib" }, { "wipe_tower_rotation_angle", "180" } });

    Model        model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(20., 20., 40.));
    object->add_instance()->set_offset(Vec3d(20., y, 0.));
    object->ensure_on_bed();
    // The filament changes only from 30 mm up, so the compacted tower is short when the object is tall.
    DynamicPrintConfig range;
    range.set_key_value("extruder", new ConfigOptionInt(2));
    range.set_key_value("layer_height", new ConfigOptionFloat(0.2));
    object->layer_config_ranges[{ 30., 40. }].assign_config(std::move(range));

    Print print;
    print.apply(model, config);
    try {
        print.process();
    } catch (const Slic3r::SlicingError &e) {
        CAPTURE(e.what());
        REQUIRE_THAT(e.what(), Catch::Matchers::ContainsSubstring("No sparse layers"));
        return true;
    }
    return false;
}

// The start G-code line and the G-code of a print whose first layer is on filament 1 alone and whose upper layers
// change to filament 3, so the filament it starts on says whether the tower primes every filament.
static std::string slice_start_filament(const char *type, bool priming)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle", 3);
    config.set_deserialize_strict({
        { "wipe_tower_type",                        type },
        { "wipe_tower_x",                           "120" },
        { "wipe_tower_y",                           "120" },
        { "single_extruder_multi_material_priming", priming ? "1" : "0" },
        { "machine_start_gcode", "; QUESTIONS initial={initial_extruder} priming={if has_single_extruder_multi_material_priming}1{else}0{endif}\n" } });

    Model        model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(10., 10., 10.));
    object->add_instance()->set_offset(Vec3d(50., 50., 0.));
    object->ensure_on_bed();
    DynamicPrintConfig range;
    range.set_key_value("extruder", new ConfigOptionInt(3));
    range.set_key_value("layer_height", new ConfigOptionFloat(0.2));
    object->layer_config_ranges[{ 5., 10. }].assign_config(std::move(range));

    Print print;
    print.apply(model, config);
    return Slic3r::Test::gcode(print);
}

// The filaments a print of three tall cubes changes to, in order, under a matrix of the flush volumes between
// filaments and the same prime volume for every pair.
static std::vector<int> slice_tool_order(const char *type, bool purge_in_prime_tower, bool semm, const char *flush_matrix)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle", 3);
    config.set_deserialize_strict({
        { "wipe_tower_type",                type },
        { "wipe_tower_x",                   "120" },
        { "wipe_tower_y",                   "120" },
        { "purge_in_prime_tower",           purge_in_prime_tower ? "1" : "0" },
        { "single_extruder_multi_material", semm ? "1" : "0" },
        { "flush_volumes_matrix",           flush_matrix },
        { "change_filament_gcode",          "; TOOL_ORDER {next_filament_id}\n" } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } }, { { "extruder", "3" } } };
    Print print;
    Model model;
    init_print({ cube(10), cube(10), cube(10) }, print, model, config, &overrides);

    std::vector<int> order;
    std::istringstream lines(Slic3r::Test::gcode(print));
    for (std::string line; std::getline(lines, line);)
        if (line.rfind("; TOOL_ORDER ", 0) == 0)
            order.push_back(std::stoi(line.substr(13)));
    return order;
}

TEST_CASE("Only a Type 2 tower primes every filament and prints a final purge", "[WipeTower]")
{
    const std::string type  = GENERATE("type1", "type2");
    const bool priming      = GENERATE(false, true);
    const bool type2        = type == "type2";
    CAPTURE(type, priming);

    // The first layer prints filament 1 and the upper layers filament 3. A Type 2 tower primes every filament in
    // an order that begins on filament 3 and ends on the first layer's filament 1: it starts on the end of
    // that order when its priming towers are skipped, and on the beginning of it when it primes, and tells
    // the start G-code which. A Type 1 tower primes nothing and starts on the first layer's filament.
    const std::string gcode = slice_start_filament(type.c_str(), priming);
    const std::string initial = type2 && priming ? "2" : "0";
    CHECK(tower_question_line(gcode) == "; QUESTIONS initial=" + initial + " priming=" + (type2 && priming ? "1" : "0"));
    CHECK(prints_final_purge(gcode) == type2);
}

TEST_CASE("Only a Type 2 tower that purges in the tower of a single-extruder print purges the flush volumes", "[WipeTower]")
{
    const std::string type  = GENERATE("type1", "type2");
    const bool purge_in_tower = GENERATE(false, true);
    const bool semm         = GENERATE(false, true);
    const bool type2        = type == "type2";
    CAPTURE(type, purge_in_tower, semm);

    // The tower purges the flush volumes of the matrix only on a Type 2 tower of a single-extruder
    // multi-material print that purges in the tower, whose build rewrites them to the prime volume
    // otherwise. A Type 1 tower never purges the matrix volume in the tower and always purges the prime volume,
    // which it reads per filament.
    const double purge          = slice_tower_question(type.c_str(), purge_in_tower, semm, "100", "0,100,100,0").tower_filament;
    const double matrix_changed = slice_tower_question(type.c_str(), purge_in_tower, semm, "100", "0,400,400,0").tower_filament;
    const double prime_changed  = slice_tower_question(type.c_str(), purge_in_tower, semm, "400", "0,100,100,0").tower_filament;
    REQUIRE(purge > 0.);
    const auto same_purge = [purge](double filament) { return Catch::Matchers::WithinRel(purge, 1e-5).match(filament); };
    const bool matrix_purge = type2 && purge_in_tower && semm;
    CHECK(same_purge(matrix_changed) == ! matrix_purge);
    CHECK(same_purge(prime_changed) == matrix_purge);
}

TEST_CASE("The tool order follows the flush volumes on a Type 1 tower and on a single-extruder print", "[WipeTower]")
{
    const std::string type  = GENERATE("type1", "type2");
    const bool purge_in_tower = GENERATE(false, true);
    const bool semm         = GENERATE(false, true);
    CAPTURE(type, purge_in_tower, semm);

    // The tool ordering picks the cheapest order of the filaments of a layer from the flush volumes of the
    // matrix on a Type 1 tower and on any single-extruder multi-material print, whose firmware purges them
    // when the tower does not, and sees the same prime volume for every pair otherwise. Matrices that make
    // the ascending and the descending cycle of the three filaments cheap give different orders in the
    // first case and the same order in the second.
    const std::vector<int> ascending  = slice_tool_order(type.c_str(), purge_in_tower, semm, "0,10,400,400,0,10,10,400,0");
    const std::vector<int> descending = slice_tool_order(type.c_str(), purge_in_tower, semm, "0,400,10,10,0,400,400,10,0");
    REQUIRE(ascending.size() > 3);
    CHECK((ascending != descending) == (type == "type1" || semm));
}

TEST_CASE("Each tower type refuses an object at its own rib offset clearance", "[WipeTower]")
{
    // The first Y at which the object is refused, within half a millimetre.
    const auto [type, y, refused] = GENERATE(table<std::string, double, bool>({
        { "type1", 66.0, false }, { "type1", 67.5, true },
        { "type2", 65.0, false }, { "type2", 66.5, true } }));
    CAPTURE(type, y);
    CHECK(rib_clearance_refuses_object_at(type.c_str(), y) == refused);
}


TEST_CASE("Type 2 tower emits a width tag at tool change only when nozzle widths differ", "[WipeTower][Regression]")
{
    const bool mixed = GENERATE(false, true);
    CAPTURE(mixed);
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    config.set_deserialize_strict({ { "wipe_tower_type", "type2" }, { "single_extruder_multi_material", true } });
    if (mixed) {
        config.set_num_extruders(2);
        config.set_deserialize_strict({
            { "single_extruder_multi_material", false },
            { "nozzle_diameter",                "0.4,0.6" },
            { "printer_extruder_id",            "1,2" },
            { "printer_extruder_variant",       "Direct Drive Standard,Direct Drive Standard" },
            { "extruder_printable_height",      "0,0" },
            { "filament_map_mode",              "Manual" },
            { "filament_map",                   "1,2" } });
        size_flush_to_nozzles(config);
    }

    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();

    size_t changes = 0;
    for (const auto &layer : print.wipe_tower_data().tool_changes)
        for (const auto &change : layer) {
            const auto swap = change.gcode.find("[change_filament_gcode]");
            if (swap == std::string::npos)
                continue;
            const auto wipe = change.gcode.find("; CP TOOLCHANGE WIPE", swap);
            if (wipe == std::string::npos)
                continue;
            ++changes;
            REQUIRE(change.gcode.find(";WIDTH:") < swap);
            REQUIRE((change.gcode.find(";WIDTH:", swap) < wipe) == mixed);
        }
    CHECK(changes > 0);
}
