#ifndef slic3r_RetractWhenCrossingPerimeters_hpp_
#define slic3r_RetractWhenCrossingPerimeters_hpp_

#include <vector>

#include "../AABBTreeIndirect.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/ExPolygon.hpp"

namespace Slic3r {

// Forward declarations.
class Layer;
class Polyline;

class RetractWhenCrossingPerimeters
{
public:
    bool    travel_inside_internal_regions(const Layer &layer, const Polyline &travel);
    // Patched: true when the travel leaves the area printed at the layer's print_z - the object's lslices, the support
    // islands and the area the support lines cover - grown by `tolerance`, i.e. it crosses space where no filament goes
    // on this layer (a gap, a hole, outside the part). On a support layer without islands (raft layers, classic tree
    // support) returns false.
    bool    travel_crosses_empty_space(const Layer &layer, const Polyline &travel, coord_t tolerance);

private:
    using AABBTree = AABBTreeIndirect::Tree<2, coord_t>;
    // Last object layer visited, for which a cache of internal islands was created.
    const Layer                        *m_layer { nullptr };
    // Internal islands only, referencing data owned by m_layer->regions()->surfaces().
    std::vector<const ExPolygon*>       m_internal_islands;
    // Search structure over internal islands.
    AABBTree                            m_aabbtree_internal_islands;

    // Patched: cache for travel_crosses_empty_space(), for m_printed_layer / m_printed_tolerance.
    const Layer                        *m_printed_layer { nullptr };
    coord_t                             m_printed_tolerance { 0 };
    // The layer's printed area grown by the tolerance, as disjoint islands.
    ExPolygons                          m_printed_islands;
    AABBTree                            m_aabbtree_printed_islands;
};

} // namespace Slic3r

#endif // slic3r_RetractWhenCrossingPerimeters_hpp_
