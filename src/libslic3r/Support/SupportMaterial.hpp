#ifndef slic3r_SupportMaterial_hpp_
#define slic3r_SupportMaterial_hpp_

#include "libslic3r/Polygon.hpp"
#include "PrintConfig.hpp"
#include "Slicing.hpp"
#include "SupportLayer.hpp"
#include "SupportParameters.hpp"
#include <vector>
#include "libslic3r/libslic3r.h"
#include "libslic3r/Config.hpp"
namespace Slic3r {

class PrintObject;
class PrintConfig;
class PrintObjectConfig;

// This class manages raft and supports for a single PrintObject.
// Instantiated by Slic3r::Print::Object->_support_material()
// This class is instantiated before the slicing starts as Object.pm will query
// the parameters of the raft to determine the 1st layer height and thickness.
class PrintObjectSupportMaterial
{
public:
	PrintObjectSupportMaterial(const PrintObject *object, const SlicingParameters &slicing_params);

	// Is raft enabled?
	bool 		has_raft() 					const { return m_slicing_params.has_raft(); }
	// Has any support?
	bool 		has_support()				const { return m_object_config->enable_support.value || m_object_config->enforce_support_layers; }
	bool 		build_plate_only() 			const { return this->has_support() && m_object_config->support_on_build_plate_only.value; }
	// BBS
	bool 		synchronize_layers()		const { return /*m_slicing_params.zero_gap_interface_top && */!m_print_config->independent_support_layer_height.value; }
	bool 		has_contact_loops() 		const { return m_object_config->support_interface_loop_pattern.value; }

	// Generate support material for the object.
	// New support layers will be added to the object,
	// with extrusion paths and islands filled in for each support layer.
	void 		generate(PrintObject &object);

private:
	std::vector<Polygons> buildplate_covered(const PrintObject &object) const;

	// Generate top contact layers supporting overhangs.
	// For a soluble interface material synchronize the layer heights with the object, otherwise leave the layer height undefined.
	// If supports over bed surface only are requested, don't generate contact layers over an object.
	// overhangs_to_hold: per object layer, the overhangs support holds up (without Normal support expansion), and the
	// enforcers.
	SupportGeneratorLayersPtr top_contact_layers(const PrintObject &object, const std::vector<Polygons> &buildplate_covered, SupportGeneratorLayerStorage &layer_storage,
	    std::vector<Polygons> &overhangs_to_hold) const;

	// Generate bottom contact layers supporting the top contact layers.
	// For a soluble interface material synchronize the layer heights with the object, 
	// otherwise set the layer height to a bridging flow of a support interface nozzle.
	SupportGeneratorLayersPtr bottom_contact_layers_and_layer_support_areas(
		const PrintObject &object, const SupportGeneratorLayersPtr &top_contacts, std::vector<Polygons> &buildplate_covered, 
		SupportGeneratorLayerStorage &layer_storage, std::vector<Polygons> &layer_support_areas) const;

	// Trim the top_contacts layers with the bottom_contacts layers if they overlap, so there would not be enough vertical space for both of them.
	void trim_top_contacts_by_bottom_contacts(const PrintObject &object, const SupportGeneratorLayersPtr &bottom_contacts, SupportGeneratorLayersPtr &top_contacts) const;

	// Generate raft layers and the intermediate support layers between the bottom contact and top contact surfaces.
	SupportGeneratorLayersPtr raft_and_intermediate_support_layers(
	    const PrintObject   &object,
	    const SupportGeneratorLayersPtr   &bottom_contacts,
	    const SupportGeneratorLayersPtr   &top_contacts,
	    SupportGeneratorLayerStorage	  &layer_storage) const;

	// Fill in the base layers with polygons.
	void generate_base_layers(
	    const PrintObject   &object,
	    const SupportGeneratorLayersPtr   &bottom_contacts,
	    const SupportGeneratorLayersPtr   &top_contacts,
	    SupportGeneratorLayersPtr         &intermediate_layers,
	    const std::vector<Polygons> &layer_support_areas) const;



	// Gap left next to a sharp tail (an island too small to stand on its own, e.g. with a raft every first-layer island
	// at most 6 mm wide in X or Y, and the layers above it while they stay that narrow) that overlaps the layer in Z.
	enum class SharpTailGap {
	    Stock,   // the fixed sharp_tail_xy_gap (0.2 mm), whatever gap_xy is
	    AtLeast, // max(gap_xy, sharp_tail_xy_gap)
	    Gap,     // gap_xy, like next to any other island
	};
	// Gap at sharp tails for the trims at the interface gap (contacts, interface layers, the base before it is trimmed to
	// its own gap): with an interface gap smaller than the base gap, the interface keeps its own gap there too, and the
	// base is trimmed to max(base gap, 0.2 mm) afterwards. Otherwise stock.
	SharpTailGap interface_sharp_tail_gap() const {
	    return m_support_params.gap_xy_interface + EPSILON < m_support_params.gap_xy ? SharpTailGap::Gap : SharpTailGap::Stock;
	}

	// Trim support layers by an object to leave a defined gap between
	// the support volume and the object.
	void trim_support_layers_by_object(
	    const PrintObject   &object,
	    SupportGeneratorLayersPtr         &support_layers,
	    const coordf_t       gap_extra_above,
	    const coordf_t       gap_extra_below,
	    const coordf_t       gap_xy,
	    // > 0: after trimming, drop pieces narrower than this that lie within this distance of the trimmed band.
	    const coordf_t       min_width_near_object = 0.,
	    const SharpTailGap   sharp_tail_gap = SharpTailGap::Stock,
	    // Per object layer, the area below it that holds up the object's overhangs (see generate()): thin pieces inside
	    // it are not dropped by min_width_near_object. nullptr: none.
	    const std::vector<Polygons> *held_below = nullptr) const;

	// Object outline (object layers overlapping the support layer in Z, plus the extra Z gaps) offset by gap_xy_scaled.
	// idx_object_layer_overlapping: search start, size_t(-1) = binary search; left at the first overlapping object layer.
	Polygons object_trimming_polygons(
	    const PrintObject            &object,
	    const SupportGeneratorLayer  &support_layer,
	    const coordf_t                gap_extra_above,
	    const coordf_t                gap_extra_below,
	    const float                   gap_xy_scaled,
	    size_t                       &idx_object_layer_overlapping,
	    const SharpTailGap            sharp_tail_gap = SharpTailGap::Stock) const;

	// Separate interface / base XY gaps: step the gap of the interface layers between a contact and the base.
	// The layer k layers away from its contact (contact = 0) keeps
	// gap_interface + (gap_base - gap_interface) * k / n, n = layers printed with the interface filament (contact included),
	// so the interface narrows (or widens) evenly from the contact gap toward the base gap. Islands that would rest on
	// nothing (no support directly below) keep the interface gap, to bridge wall to wall.
	void taper_interface_layers_xy_gap(
	    const PrintObject                 &object,
	    const SupportGeneratorLayersPtr   &top_contacts,
	    const SupportGeneratorLayersPtr   &bottom_contacts,
	    const SupportGeneratorLayersPtr   &intermediate_layers,
	    const SupportGeneratorLayersPtr   &base_interface_layers,
	    SupportGeneratorLayersPtr         &interface_layers) const;

/*
	void generate_pillars_shape();
	void clip_with_shape();
*/

	// Following objects are not owned by SupportMaterial class.
	const PrintConfig 		*m_print_config;
	const PrintObjectConfig *m_object_config;
	// Pre-calculated parameters shared between the object slicer and the support generator,
	// carrying information on a raft, 1st layer height, 1st object layer height, gap between the raft and object etc.
	SlicingParameters	     m_slicing_params;
	// Various precomputed support parameters to be shared with external functions.
	SupportParameters   	 m_support_params;
};

} // namespace Slic3r

#endif /* slic3r_SupportMaterial_hpp_ */
