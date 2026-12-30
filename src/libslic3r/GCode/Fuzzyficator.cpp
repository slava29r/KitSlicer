#include "Fuzzyficator.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

namespace Slic3r {

namespace {

bool starts_with(const std::string &s, const std::string &prefix)
{
    return s.size() >= prefix.size() && s.compare(0, prefix.size(), prefix) == 0;
}

bool contains(const std::string &s, const std::string &sub)
{
    return s.find(sub) != std::string::npos;
}

// Parse a G-code token value, e.g. "X12.34" -> 12.34, "F600" -> 600.
double token_value(const std::string &tok, char axis)
{
    if (tok.empty() || tok[0] != axis)
        return 0.0;
    try {
        return std::stod(tok.substr(1));
    } catch (...) {
        return 0.0;
    }
}

bool has_token(const std::string &line, char axis)
{
    std::istringstream iss(line);
    std::string tok;
    while (iss >> tok)
        if (! tok.empty() && tok[0] == axis)
            return true;
    return false;
}

double token_or(const std::string &line, char axis, double fallback)
{
    std::istringstream iss(line);
    std::string tok;
    while (iss >> tok)
        if (! tok.empty() && tok[0] == axis)
            return token_value(tok, axis);
    return fallback;
}

std::string fmt(double v)
{
    std::ostringstream oss;
    oss.setf(std::ios::fixed);
    oss.precision(4);
    oss << v;
    return oss.str();
}

double uniform(std::mt19937 &rng, double lo, double hi)
{
    if (hi <= lo)
        return lo;
    std::uniform_real_distribution<double> dist(lo, hi);
    return dist(rng);
}

} // namespace

Fuzzyficator::Fuzzyficator(const FullPrintConfig &config)
    : m_enabled(config.fuzzyficator.value),
      m_resolution(config.fuzzyficator_resolution.value),
      m_z_min(config.fuzzyficator_z_min.value),
      m_z_max(config.fuzzyficator_z_max.value),
      m_connect_walls(config.fuzzyficator_connect_walls.value),
      m_speed(config.fuzzyficator_speed.value),
      m_compensate_extrusion(config.fuzzyficator_compensate_extrusion.value),
      m_lower_surface(config.fuzzyficator_lower_surface.value),
      m_top_surface(config.fuzzyficator_top_surface.value),
      m_bridge_compensation_multiplier(config.fuzzyficator_bridge_compensation_multiplier.value),
      m_min_support_distance(config.fuzzyficator_min_support_distance.value),
      m_support_contact_dist(config.support_bottom_z_distance.value)
{
    if (m_resolution <= 0.)
        m_resolution = 0.3;
}

std::vector<std::string> Fuzzyficator::interpolate(Point start, Point end, double total_extrusion, bool bridge)
{
    const double distance = std::sqrt((end.x - start.x) * (end.x - start.x) +
                                     (end.y - start.y) * (end.y - start.y) +
                                     (end.z - start.z) * (end.z - start.z));
    if (distance == 0.)
        return {};
    const int num_segments = std::max(1, int(distance / m_resolution));
    std::vector<std::string> out;
    out.reserve(static_cast<size_t>(num_segments) + 1);
    const double extrusion_per_segment = total_extrusion / num_segments;
    for (int i = 0; i <= num_segments; ++i) {
        const double t = static_cast<double>(i) / num_segments;
        double x = start.x + (end.x - start.x) * t;
        double y = start.y + (end.y - start.y) * t;
        double z = start.z + (end.z - start.z) * t;
        double disp;
        if (m_connect_walls && (i == 0 || i == num_segments)) {
            disp = 0.0;
        } else if (bridge) {
            disp = -uniform(m_rng, m_z_min - m_z_max, m_support_contact_dist - m_min_support_distance);
        } else {
            disp = uniform(m_rng, m_z_min, m_z_max);
        }
        z += disp;
        if (! bridge)
            z = std::max(m_current_layer_height, z);
        double comp = std::sqrt(m_resolution * m_resolution + disp * disp) / m_resolution;
        if (bridge)
            comp = std::pow(comp, m_bridge_compensation_multiplier);
        const double e = m_compensate_extrusion ? extrusion_per_segment * comp : extrusion_per_segment;
        out.push_back("G1 X" + fmt(x) + " Y" + fmt(y) + " Z" + fmt(z) + " E" + fmt(e) + "\n");
    }
    return out;
}

std::string Fuzzyficator::process_line(const std::string &line, std::vector<std::string> &out)
{
    // Layer change: reset section state, as in the Python version.
    if (starts_with(line, ";LAYER_CHANGE") || starts_with(line, "; CHANGE_LAYER")) {
        m_in_top_solid_infill = false;
        m_in_bridge = false;
        m_has_overhang_in_layer = false;
        m_previous_point.reset();
        out.push_back(line);
        return out.back();
    }
    if (starts_with(line, ";TYPE:Overhang wall") || starts_with(line, "; FEATURE: Overhang wall")) {
        m_has_overhang_in_layer = true;
        out.push_back(line);
        return out.back();
    }
    if ((starts_with(line, ";TYPE:Top surface") || starts_with(line, "; FEATURE: Top surface")) && m_top_surface) {
        m_in_top_solid_infill = true;
        m_previous_point.reset();
        if (has_token(line, 'F'))
            m_current_speed = token_or(line, 'F', m_current_speed);
        out.push_back(line);
        if (m_speed > 0.)
            out.push_back("G1 F" + fmt(m_speed) + "\n");
        return out.back();
    }
    if ((starts_with(line, ";TYPE:Bridge") || starts_with(line, "; FEATURE: Bridge")) && m_lower_surface && m_has_overhang_in_layer) {
        m_in_bridge = true;
        m_previous_point.reset();
        if (has_token(line, 'F'))
            m_current_speed = token_or(line, 'F', m_current_speed);
        out.push_back(line);
        if (m_speed > 0.)
            out.push_back("G1 F" + fmt(m_speed) + "\n");
        return out.back();
    }
    if (starts_with(line, ";TYPE:") || starts_with(line, "; FEATURE:")) {
        // Any other feature ends the fuzzy section and restores its speed.
        if ((m_in_top_solid_infill || m_in_bridge) && m_current_speed >= 0.)
            out.push_back("G1 F" + fmt(m_current_speed) + "\n");
        m_in_top_solid_infill = false;
        m_in_bridge = false;
        out.push_back(line);
        return out.back();
    }
    // Z-only move: track the layer height (Python handle_z_movement).
    if (starts_with(line, "G1") && has_token(line, 'Z') && ! has_token(line, 'X') && ! has_token(line, 'Y')) {
        m_current_layer_height = token_or(line, 'Z', m_current_layer_height);
        out.push_back(line);
        return out.back();
    }
    if ((m_in_top_solid_infill || m_in_bridge) && starts_with(line, "G1") && has_token(line, 'X') && has_token(line, 'Y')) {
        if (has_token(line, 'E') && m_previous_point.has_value()) {
            Point end{ token_or(line, 'X', m_previous_point->x), token_or(line, 'Y', m_previous_point->y),
                       token_or(line, 'Z', m_previous_point->z) };
            auto segs = interpolate(*m_previous_point, end, token_or(line, 'E', 0.), m_in_bridge);
            for (auto &s : segs)
                out.push_back(std::move(s));
            out.push_back("; " + line + "\n");
            m_previous_point = end;
        } else {
            // Travel move: remember the point, pass through unchanged.
            m_previous_point = Point{ token_or(line, 'X', 0.), token_or(line, 'Y', 0.),
                                     token_or(line, 'Z', m_current_layer_height) };
            out.push_back(line);
        }
        return out.back();
    }
    out.push_back(line);
    return out.back();
}

std::string Fuzzyficator::process_layer(std::string gcode)
{
    if (! m_enabled)
        return gcode;
    std::vector<std::string> out;
    std::istringstream iss(gcode);
    std::string line;
    while (std::getline(iss, line)) {
        // getline drops the trailing '\n'; process_line appends its own.
        process_line(line, out);
    }
    std::string result;
    for (auto &l : out)
        result += l + (l.empty() || l.back() != '\n' ? "\n" : "");
    return result;
}

} // namespace Slic3r
