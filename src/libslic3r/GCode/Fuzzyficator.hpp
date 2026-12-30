#ifndef slic3r_GCode_Fuzzyficator_hpp_
#define slic3r_GCode_Fuzzyficator_hpp_

#include "../PrintConfig.hpp"
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace Slic3r {

// Native port of TengerTechnologies/Fuzzyficator (Fuzzyficator.py): a G-code
// postprocessing pass that displaces Z randomly within [z_min, z_max] on top
// surfaces and overhang bridges, segmenting extrusion moves by a resolution,
// and compensating the extrusion for the added distance. Runs per layer, in
// the pipeline between layer generation and the cooling buffer, so it composes
// with wave overhangs and fine layers (both are already in the layer G-code
// when this filter runs).
class Fuzzyficator
{
public:
    explicit Fuzzyficator(const FullPrintConfig &config);
    ~Fuzzyficator() = default;

    // Process one layer of G-code. State (section flags, previous point,
    // layer height) is reset on layer-change markers, as in the Python version.
    std::string process_layer(std::string gcode);

private:
    struct Point
    {
        double x, y, z;
    };

    bool    m_enabled;
    double  m_resolution;          // segment size, mm
    double  m_z_min, m_z_max;      // top-surface displacement range, mm
    bool    m_connect_walls;       // first/last segment at wall height
    double  m_speed;               // fuzzy section speed, mm/min (0 = unchanged)
    bool    m_compensate_extrusion;
    bool    m_lower_surface;       // overhang bridges
    bool    m_top_surface;
    double  m_bridge_compensation_multiplier;
    double  m_min_support_distance;
    double  m_support_contact_dist;

    bool    m_in_top_solid_infill = false;
    bool    m_in_bridge           = false;
    bool    m_has_overhang_in_layer = false;
    double  m_current_layer_height = 0.0;
    double  m_current_speed        = -1.0; // -1: none seen
    std::optional<Point> m_previous_point;
    std::mt19937 m_rng{ 12345u };

    std::vector<std::string> interpolate(Point start, Point end, double total_extrusion, bool bridge);
    std::string process_line(const std::string &line, std::vector<std::string> &out);
};

} // namespace Slic3r

#endif // slic3r_GCode_Fuzzyficator_hpp_
