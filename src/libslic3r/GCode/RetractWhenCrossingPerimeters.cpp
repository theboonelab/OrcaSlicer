#include "../ClipperUtils.hpp"
#include "../Layer.hpp"
#include "../Print.hpp"
#include "../Polyline.hpp"
#include "libslic3r/Surface.hpp"
#include <vector>
#include "libslic3r/AABBTreeIndirect.hpp"
#include <cstddef>
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/libslic3r.h"
#include <cassert>
#include "libslic3r/Polygon.hpp"

#include "RetractWhenCrossingPerimeters.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/SurfaceCollection.hpp"

namespace Slic3r {

bool RetractWhenCrossingPerimeters::travel_inside_internal_regions(const Layer &layer, const Polyline &travel)
{
    if (m_layer != &layer) {
        // Update cache.
        m_layer = &layer;
        m_internal_islands.clear();
        m_aabbtree_internal_islands.clear();
        // Collect expolygons of internal slices.
        for (const LayerRegion *layerm : layer.regions())
            for (const Surface &surface : layerm->get_slices().surfaces)
                if (surface.is_internal())
                    m_internal_islands.emplace_back(&surface.expolygon);
        // Calculate bounding boxes of internal slices.
        std::vector<AABBTreeIndirect::BoundingBoxWrapper> bboxes;
        bboxes.reserve(m_internal_islands.size());
        for (size_t i = 0; i < m_internal_islands.size(); ++ i)
            bboxes.emplace_back(i, get_extents(*m_internal_islands[i]));
        // Build AABB tree over bounding boxes of internal slices.
        m_aabbtree_internal_islands.build_modify_input(bboxes);
    }

    BoundingBox           bbox_travel = get_extents(travel);
    AABBTree::BoundingBox bbox_travel_eigen{ bbox_travel.min, bbox_travel.max };
    int result = -1;
    bbox_travel.offset(SCALED_EPSILON);
    AABBTreeIndirect::traverse(m_aabbtree_internal_islands, 
        [&bbox_travel_eigen](const AABBTree::Node &node) {
            return bbox_travel_eigen.intersects(node.bbox);
        },
        [&travel, &bbox_travel, &result, &islands = m_internal_islands](const AABBTree::Node &node) {
            assert(node.is_leaf());
            assert(node.is_valid());
            Polygons clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*islands[node.idx], bbox_travel);
            if (diff_pl(travel, clipped).empty()) {
                // Travel path is completely inside an "internal" island. Don't retract.
                result = int(node.idx);
                // Stop traversal.
                return false;
            }
            // Continue traversal.
            return true;
        });
    return result != -1;
}

// Patched: retract on short travels that cross empty space.
// Area printed at the layer's print_z: the object's slices, plus the support islands and the area the support lines
// cover (they reach slightly past the islands). Empty for a support layer without islands (raft, classic tree support).
static Polygons printed_area(const Layer &layer)
{
    const PrintObject  *object        = layer.object();
    const SupportLayer *support_layer = dynamic_cast<const SupportLayer*>(&layer);
    if (support_layer != nullptr && support_layer->support_islands.empty())
        return {};
    const Layer *object_layer = support_layer == nullptr ? &layer :
                                object != nullptr ? object->get_layer_at_printz(layer.print_z, EPSILON) : nullptr;
    if (support_layer == nullptr && object != nullptr)
        support_layer = object->get_support_layer_at_printz(layer.print_z, EPSILON);
    Polygons polys;
    if (object_layer != nullptr)
        polygons_append(polys, to_polygons(object_layer->lslices));
    if (support_layer != nullptr && ! support_layer->support_islands.empty()) {
        polygons_append(polys, to_polygons(support_layer->support_islands));
        support_layer->support_fills.polygons_covered_by_width(polys, 0.f);
    }
    return polys;
}

bool RetractWhenCrossingPerimeters::travel_crosses_empty_space(const Layer &layer, const Polyline &travel, coord_t tolerance)
{
    if (m_printed_layer != &layer || m_printed_tolerance != tolerance) {
        // Update cache.
        m_printed_layer     = &layer;
        m_printed_tolerance = tolerance;
        m_printed_islands.clear();
        m_aabbtree_printed_islands.clear();
        if (Polygons printed = printed_area(layer); ! printed.empty())
            // Union, then grow: a travel inside the printed area lies inside a single island.
            m_printed_islands = offset_ex(union_ex(printed), float(tolerance));
        std::vector<AABBTreeIndirect::BoundingBoxWrapper> bboxes;
        bboxes.reserve(m_printed_islands.size());
        for (size_t i = 0; i < m_printed_islands.size(); ++ i)
            bboxes.emplace_back(i, get_extents(m_printed_islands[i]));
        m_aabbtree_printed_islands.build_modify_input(bboxes);
    }
    // No printed area known for this layer (raft layer, classic tree support): keep the minimum travel rule.
    if (m_printed_islands.empty() || travel.points.size() < 2)
        return false;

    BoundingBox           bbox_travel = get_extents(travel);
    AABBTree::BoundingBox bbox_travel_eigen{ bbox_travel.min, bbox_travel.max };
    int result = -1;
    bbox_travel.offset(SCALED_EPSILON);
    AABBTreeIndirect::traverse(m_aabbtree_printed_islands,
        [&bbox_travel_eigen](const AABBTree::Node &node) {
            return bbox_travel_eigen.intersects(node.bbox);
        },
        [&travel, &bbox_travel, &result, &islands = m_printed_islands](const AABBTree::Node &node) {
            assert(node.is_leaf());
            assert(node.is_valid());
            Polygons clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(islands[node.idx], bbox_travel);
            if (diff_pl(travel, clipped).empty()) {
                // Travel path is completely inside one printed island.
                result = int(node.idx);
                return false;
            }
            return true;
        });
    return result == -1;
}

} // namespace Slic3r
