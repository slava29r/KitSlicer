#include "AdaptiveLayerMerge.hpp"

#include "libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace Slic3r {

bool AdaptiveLayerHeightRange::contains(double height) const
{
    return height >= min_height - EPSILON && height <= max_height + EPSILON;
}

// The printable layer height window of a single nozzle diameter, derived from the diameter itself:
// 0.2 -> 0.04..0.14, 0.4 -> 0.08..0.28, 0.6 -> 0.12..0.42, 0.8 -> 0.16..0.56.
// min_layer_height / max_layer_height cannot be used here: those options are indexed by extruder, so on a
// machine carrying more nozzle diameters than extruders ConfigOptionFloats::get_at() falls back to the
// first slot (values.front(), see Config.hpp) and silently returns the window of a different nozzle.
AdaptiveLayerHeightRange adaptive_layer_height_range(double nozzle_diameter)
{
    return { 0.2 * nozzle_diameter, 0.7 * nozzle_diameter };
}

float support_top_z_for_nozzle(double nozzle_diameter)
{
    static constexpr std::pair<double, float> table[] = {{0.2, 0.1f}, {0.4, 0.2f}, {0.6, 0.2f}, {0.8, 0.4f}};
    const std::pair<double, float> *best = &table[0];
    for (const std::pair<double, float> &entry : table)
        if (std::abs(entry.first - nozzle_diameter) < std::abs(best->first - nozzle_diameter))
            best = &entry;
    return best->second;
}

ExPolygons adaptive_printable_pieces(ExPolygons pieces, double nozzle_diameter)
{
    const double min_area = 0.25 * nozzle_diameter * nozzle_diameter;
    const float  erosion  = float(scale_(0.5 * nozzle_diameter));
    pieces.erase(std::remove_if(pieces.begin(), pieces.end(), [min_area, erosion](const ExPolygon &piece) {
                     return piece.area() * SCALING_FACTOR * SCALING_FACTOR < min_area ||
                            (erosion > 0.f && shrink_ex(ExPolygons { piece }, erosion).empty());
                 }), pieces.end());
    return pieces;
}

ExPolygons adaptive_printable_core(ExPolygons pieces, double nozzle_diameter)
{
    // The area / erosion test runs first, so degenerate slivers never reach the offset below.
    pieces = adaptive_printable_pieces(std::move(pieces), nozzle_diameter);
    const float radius = float(scale_(0.5 * nozzle_diameter));
    if (pieces.empty() || radius <= 0.f)
        return pieces;
    ExPolygons core;
    for (const ExPolygon &piece : pieces) {
        // Clamp to the original piece: the opening only removes what no bead fits into.
        ExPolygons opened = intersection_ex(opening_ex(ExPolygons{ piece }, radius), ExPolygons{ piece });
        append(core, std::move(opened));
    }
    return adaptive_printable_pieces(std::move(core), nozzle_diameter);
}

ExPolygons adaptive_suppressed_orphan_area(const Layer &layer)
{
    Polygons suppressed;
    Polygons extruded;
    for (const LayerRegion *layerm : layer.regions()) {
        if (layerm->adaptive_merge_patches.empty()) {
            polygons_append(extruded, to_polygons(layerm->slices.surfaces));
            continue;
        }
        for (const AdaptiveMergePatch &patch : layerm->adaptive_merge_patches) {
            // Only an orphan carries an explicit footprint. The whole-region marker of a band is left out: the
            // region's material there lies under another extrusion, which is what stands on that step.
            if (patch.group_top && patch.area().empty() && patch.has_suppressed_area())
                polygons_append(suppressed, to_polygons(patch.suppressed_area()));
            else
                polygons_append(extruded, to_polygons(patch.area()));
        }
    }
    if (suppressed.empty())
        return {};
    // A slab spanning this step may still stand where another region lost its orphan.
    return extruded.empty() ? union_ex(suppressed) : diff_ex(union_ex(suppressed), union_ex(extruded));
}

bool has_multiple_used_nozzle_diameters(const PrintConfig &print_config, const std::vector<unsigned int> &filament_ids)
{
    double first = 0.;
    for (unsigned int filament_id : filament_ids) {
        const double diameter = nozzle_diameter_for_filament(print_config, int(filament_id) + 1, false);
        if (diameter <= EPSILON)
            continue;
        if (first <= EPSILON)
            first = diameter;
        else if (std::abs(diameter - first) > EPSILON)
            return true;
    }
    return false;
}

size_t adaptive_layer_band_size(double nozzle_diameter, double min_nozzle_diameter, double base_layer_height)
{
    if (nozzle_diameter <= EPSILON || min_nozzle_diameter <= EPSILON || base_layer_height <= EPSILON)
        return 1;

    const AdaptiveLayerHeightRange range = adaptive_layer_height_range(nozzle_diameter);
    // The layer stack is sliced for the smallest nozzle, so the diameter ratio is the number of layers a
    // larger nozzle covers with one extrusion.
    size_t size = size_t(std::max(1., std::floor(nozzle_diameter / min_nozzle_diameter + 0.5)));
    // A base layer height chosen well below what the smallest nozzle needs leaves the ratio too thin to
    // extrude, so the band grows until the nozzle can lay it down in one go.
    while (double(size) * base_layer_height + EPSILON < range.min_height)
        ++size;
    // The window wins over the ratio: a band the nozzle cannot extrude is worse than a thinner one.
    while (size > 1 && double(size) * base_layer_height > range.max_height + EPSILON)
        -- size;
    return double(size) * base_layer_height + EPSILON < range.min_height ? 1 : size;
}

// Cut a span of layers into consecutive printable groups that stay as close as possible to the nozzle's
// fixed band size. Returns false when no split works, which means the span cannot be extruded by this nozzle.
bool split_adaptive_layer_span(
    const std::vector<double>              &layer_heights,
    size_t                                  bottom_idx,
    size_t                                  top_idx,
    size_t                                  preferred_band_size,
    const AdaptiveLayerHeightRange         &height_range,
    std::vector<std::pair<size_t, size_t>> &groups)
{
    groups.clear();
    if (bottom_idx > top_idx || top_idx >= layer_heights.size() || preferred_band_size == 0)
        return false;
    const size_t layer_count = top_idx - bottom_idx + 1;
    // cost[i] is the total distance from the preferred band size over the first i layers.
    const size_t unreachable = std::numeric_limits<size_t>::max();
    std::vector<size_t> cost(layer_count + 1, unreachable);
    std::vector<size_t> prev(layer_count + 1, 0);
    cost[0] = 0;
    for (size_t end = 1; end <= layer_count; ++end) {
        double height = 0.;
        for (size_t begin = end; begin-- > 0;) {
            height += layer_heights[bottom_idx + begin];
            if (height > height_range.max_height + EPSILON)
                break;
            if (cost[begin] == unreachable || ! height_range.contains(height))
                continue;
            const size_t size    = end - begin;
            const size_t penalty = size > preferred_band_size ? size - preferred_band_size :
                                                                  preferred_band_size - size;
            // Prefer the thicker final band when two covers deviate equally from the fixed grid.
            if (cost[begin] + penalty <= cost[end]) {
                cost[end] = cost[begin] + penalty;
                prev[end] = begin;
            }
        }
    }
    if (cost[layer_count] == unreachable)
        return false;

    for (size_t end = layer_count; end > 0; end = prev[end])
        groups.emplace_back(bottom_idx + prev[end], bottom_idx + end - 1);
    std::reverse(groups.begin(), groups.end());
    return true;
}

} // namespace Slic3r
