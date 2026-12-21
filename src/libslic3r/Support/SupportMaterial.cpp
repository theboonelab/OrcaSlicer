#include "ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "ExtrusionEntity.hpp"
#include "ExtrusionEntityCollection.hpp"
#include "libslic3r/Flow.hpp"
#include "Layer.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Polyline.hpp"
#include "Print.hpp"
#include "SupportMaterial.hpp"
#include "libslic3r/Slicing.hpp"
#include "libslic3r/Support/SupportLayer.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "SupportCommon.hpp"
#include "BeltFloorContext.hpp"
#include "Geometry.hpp"
#include "Point.hpp"
#include "MutablePolygon.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Surface.hpp"
#include "libslic3r/TriangleSelector.hpp"

#include <agg/agg_rendering_buffer.h>
#include <agg/agg_renderer_base.h>
#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <iterator>
#include <cstdint>
#include <cstddef>
#include <deque>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <boost/log/trivial.hpp>
#include <boost/container/static_vector.hpp>

#include <set>
#include <numeric>
#include <tbb/parallel_for.h>
#include <tbb/spin_mutex.h>
#include <tbb/task_group.h>
#include <vector>
#include <utility>
#include <tuple>

#define SUPPORT_USE_AGG_RASTERIZER

#ifdef SUPPORT_USE_AGG_RASTERIZER
    #include <agg/agg_pixfmt_gray.h>
    #include <agg/agg_renderer_scanline.h>
    #include <agg/agg_scanline_p.h>
    #include <agg/agg_rasterizer_scanline_aa.h>
    #include <agg/agg_path_storage.h>
    #include "PNGReadWrite.hpp"
#else
    #include "EdgeGrid.hpp"
#endif // SUPPORT_USE_AGG_RASTERIZER

// #define SLIC3R_DEBUG
// #define SUPPORT_TREE_DEBUG_TO_SVG
// Make assert active if SLIC3R_DEBUG
#if defined(SLIC3R_DEBUG) || defined(SUPPORT_TREE_DEBUG_TO_SVG)
    #define DEBUG
    #define _DEBUG
    #undef NDEBUG
    #include "utils.hpp"
    #include "SVG.hpp"
#endif

#ifndef SQ
#define SQ(x) ((x)*(x))
#endif

// #undef NDEBUG
#include <cassert>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Line.hpp"
#include "libslic3r/MultiMaterialSegmentation.hpp"
#include "libslic3r/Support/SupportParameters.hpp"
#include "libslic3r/SurfaceCollection.hpp"

namespace Slic3r {

// how much we extend support around the actual contact area
//FIXME this should be dependent on the nozzle diameter!
// BBS: change from 1.5 to 1.2
#define SUPPORT_MATERIAL_MARGIN 1.2

// Increment used to reach MARGIN in steps to avoid trespassing thin objects
#define NUM_MARGIN_STEPS 3

// Dimensions of a tree-like structure to save material
#define PILLAR_SIZE (2.5)
#define PILLAR_SPACING 10

//#define SUPPORT_SURFACES_OFFSET_PARAMETERS jtMiter, 3.
//#define SUPPORT_SURFACES_OFFSET_PARAMETERS jtMiter, 1.5
#define SUPPORT_SURFACES_OFFSET_PARAMETERS jtSquare, 0.

static constexpr bool support_with_sheath = false;

#ifdef SLIC3R_DEBUG
const char* support_surface_type_to_color_name(const SupporLayerType surface_type)
{
    switch (surface_type) {
        case SupporLayerType::TopContact:     return "rgb(255,0,0)"; // "red";
        case SupporLayerType::TopInterface:   return "rgb(0,255,0)"; // "green";
        case SupporLayerType::Base:           return "rgb(0,0,255)"; // "blue";
        case SupporLayerType::BottomInterface:return "rgb(255,255,128)"; // yellow 
        case SupporLayerType::BottomContact:  return "rgb(255,0,255)"; // magenta
        case SupporLayerType::RaftInterface:  return "rgb(0,255,255)";
        case SupporLayerType::RaftBase:       return "rgb(128,128,128)";
        case SupporLayerType::Unknown:        return "rgb(128,0,0)"; // maroon
        default:                                            return "rgb(64,64,64)";
    };
}

Point export_support_surface_type_legend_to_svg_box_size()
{
    return Point(scale_(1.+10.*8.), scale_(3.)); 
}

void export_support_surface_type_legend_to_svg(SVG &svg, const Point &pos)
{
    // 1st row
    coord_t pos_x0 = pos(0) + scale_(1.);
    coord_t pos_x = pos_x0;
    coord_t pos_y = pos(1) + scale_(1.5);
    coord_t step_x = scale_(10.);
    svg.draw_legend(Point(pos_x, pos_y), "top contact"    , support_surface_type_to_color_name(SupporLayerType::TopContact));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "top iface"      , support_surface_type_to_color_name(SupporLayerType::TopInterface));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "base"           , support_surface_type_to_color_name(SupporLayerType::Base));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "bottom iface"   , support_surface_type_to_color_name(SupporLayerType::BottomInterface));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "bottom contact" , support_surface_type_to_color_name(SupporLayerType::BottomContact));
    // 2nd row
    pos_x = pos_x0;
    pos_y = pos(1)+scale_(2.8);
    svg.draw_legend(Point(pos_x, pos_y), "raft interface" , support_surface_type_to_color_name(SupporLayerType::RaftInterface));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "raft base"      , support_surface_type_to_color_name(SupporLayerType::RaftBase));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "unknown"        , support_surface_type_to_color_name(SupporLayerType::Unknown));
    pos_x += step_x;
    svg.draw_legend(Point(pos_x, pos_y), "intermediate"   , support_surface_type_to_color_name(SupporLayerType::Intermediate));
}

void export_print_z_polygons_to_svg(const char *path, SupportGeneratorLayer ** const layers, size_t n_layers)
{
    BoundingBox bbox;
    for (int i = 0; i < n_layers; ++ i)
        bbox.merge(get_extents(layers[i]->polygons));
    Point legend_size = export_support_surface_type_legend_to_svg_box_size();
    Point legend_pos(bbox.min(0), bbox.max(1));
    bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));
    SVG svg(path, bbox);
    const float transparency = 0.5f;
    for (int i = 0; i < n_layers; ++ i)
        svg.draw(union_ex(layers[i]->polygons), support_surface_type_to_color_name(layers[i]->layer_type), transparency);
    for (int i = 0; i < n_layers; ++ i)
        svg.draw(to_polylines(layers[i]->polygons), support_surface_type_to_color_name(layers[i]->layer_type));
    export_support_surface_type_legend_to_svg(svg, legend_pos);
    svg.Close();
}

void export_print_z_polygons_and_extrusions_to_svg(
    const char                                      *path, 
    SupportGeneratorLayer ** const     layers, 
    size_t                                           n_layers,
    SupportLayer                                    &support_layer)
{
    BoundingBox bbox;
    for (int i = 0; i < n_layers; ++ i)
        bbox.merge(get_extents(layers[i]->polygons));
    Point legend_size = export_support_surface_type_legend_to_svg_box_size();
    Point legend_pos(bbox.min(0), bbox.max(1));
    bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));
    SVG svg(path, bbox);
    const float transparency = 0.5f;
    for (int i = 0; i < n_layers; ++ i)
        svg.draw(union_ex(layers[i]->polygons), support_surface_type_to_color_name(layers[i]->layer_type), transparency);
    for (int i = 0; i < n_layers; ++ i)
        svg.draw(to_polylines(layers[i]->polygons), support_surface_type_to_color_name(layers[i]->layer_type));

    Polygons polygons_support, polygons_interface;
    support_layer.support_fills.polygons_covered_by_width(polygons_support, float(SCALED_EPSILON));
//    support_layer.support_interface_fills.polygons_covered_by_width(polygons_interface, SCALED_EPSILON);
    svg.draw(union_ex(polygons_support), "brown");
    svg.draw(union_ex(polygons_interface), "black");

    export_support_surface_type_legend_to_svg(svg, legend_pos);
    svg.Close();
}
#endif /* SLIC3R_DEBUG */

#ifdef SUPPORT_USE_AGG_RASTERIZER
static std::vector<unsigned char> rasterize_polygons(const Vec2i32 &grid_size, const double pixel_size, const Point &left_bottom, const Polygons &polygons)
{
    std::vector<unsigned char>                  data(grid_size.x() * grid_size.y());
    agg::rendering_buffer                       rendering_buffer(data.data(), unsigned(grid_size.x()), unsigned(grid_size.y()), grid_size.x());
    agg::pixfmt_gray8                           pixel_renderer(rendering_buffer);
    agg::renderer_base<agg::pixfmt_gray8>       raw_renderer(pixel_renderer);
    agg::renderer_scanline_aa_solid<agg::renderer_base<agg::pixfmt_gray8>> renderer(raw_renderer);
        
    renderer.color(agg::pixfmt_gray8::color_type(255));
    raw_renderer.clear(agg::pixfmt_gray8::color_type(0));

    agg::scanline_p8                            scanline;
    agg::rasterizer_scanline_aa<>               rasterizer;

    auto convert_pt = [left_bottom, pixel_size](const Point &pt) {
        return Vec2d((pt.x() - left_bottom.x()) / pixel_size, (pt.y() - left_bottom.y()) / pixel_size);
    };
    rasterizer.reset();
    for (const Polygon &polygon : polygons) {
        agg::path_storage path;
        auto it = polygon.points.begin();
        Vec2d pt_front = convert_pt(*it);
        path.move_to(pt_front.x(), pt_front.y());
        while (++ it != polygon.points.end()) {
            Vec2d pt = convert_pt(*it);
            path.line_to(pt.x(), pt.y());
        }
        path.line_to(pt_front.x(), pt_front.y());
        rasterizer.add_path(std::move(path));
    }
    agg::render_scanlines(rasterizer, scanline, renderer);
    return data;
}
// Grid has to have the boundary pixels unset.
static Polygons contours_simplified(const Vec2i32 &grid_size, const double pixel_size, Point left_bottom, const std::vector<unsigned char> &grid, coord_t offset, bool fill_holes)
{
    assert(std::abs(2 * offset) < pixel_size - 10);

    // Fill in empty cells, which have a left / right neighbor filled.
    // Fill in empty cells, which have the top / bottom neighbor filled.
    std::vector<unsigned char>        cell_inside_data;
    const std::vector<unsigned char> &cell_inside = fill_holes ? cell_inside_data : grid;
    if (fill_holes) {
        cell_inside_data = grid;
        for (int r = 1; r + 1 < grid_size.y(); ++ r) {
            for (int c = 1; c + 1 < grid_size.x(); ++ c) {
                int addr = r * grid_size.x() + c;
                if ((grid[addr - 1] != 0 && grid[addr + 1] != 0) ||
                    (grid[addr - grid_size.x()] != 0 && grid[addr + grid_size.x()] != 0))
                    cell_inside_data[addr] = true;
            }
        }
    }

    // 1) Collect the lines.
    std::vector<Line> lines;
    std::vector<std::pair<Point, int>> start_point_to_line_idx;
    for (int r = 1; r < grid_size.y(); ++ r) {
        for (int c = 1; c < grid_size.x(); ++ c) {
            int  addr    = r * grid_size.x() + c;
            bool left    = cell_inside[addr - 1] != 0;
            bool top     = cell_inside[addr - grid_size.x()] != 0;
            bool current = cell_inside[addr] != 0;
            if (left != current) {
                lines.push_back(
                    left ? 
                        Line(Point(c, r+1), Point(c, r  )) : 
                        Line(Point(c, r  ), Point(c, r+1)));
                start_point_to_line_idx.emplace_back(lines.back().a, int(lines.size()) - 1);
            }
            if (top != current) {
                lines.push_back(
                    top ? 
                        Line(Point(c  , r), Point(c+1, r)) :
                        Line(Point(c+1, r), Point(c  , r))); 
                start_point_to_line_idx.emplace_back(lines.back().a, int(lines.size()) - 1);
            }
        }
    }
    std::sort(start_point_to_line_idx.begin(), start_point_to_line_idx.end(), [](const auto &l, const auto &r){ return l.first < r.first; });

    // 2) Chain the lines.
    std::vector<char> line_processed(lines.size(), false);
    Polygons out;
    for (int i_candidate = 0; i_candidate < int(lines.size()); ++ i_candidate) {
        if (line_processed[i_candidate])
            continue;
        Polygon poly;
        line_processed[i_candidate] = true;
        poly.points.push_back(lines[i_candidate].b);
        int i_line_current = i_candidate;
        for (;;) {
            auto line_range = std::equal_range(std::begin(start_point_to_line_idx), std::end(start_point_to_line_idx), 
                std::make_pair(lines[i_line_current].b, 0), [](const auto& l, const auto& r) { return l.first < r.first; });
            // The interval has to be non empty, there shall be at least one line continuing the current one.
            assert(line_range.first != line_range.second);
            int i_next = -1;
            for (auto it = line_range.first; it != line_range.second; ++ it) {
                if (it->second == i_candidate) {
                    // closing the loop.
                    goto end_of_poly;
                }
                if (line_processed[it->second])
                    continue;
                if (i_next == -1) {
                    i_next = it->second;
                } else {
                    // This is a corner, where two lines meet exactly. Pick the line, which encloses a smallest angle with
                    // the current edge.
                    const Line &line_current = lines[i_line_current];
                    const Line &line_next = lines[it->second];
                    const Vector v1 = line_current.vector();
                    const Vector v2 = line_next.vector();
                    int64_t cross = int64_t(v1(0)) * int64_t(v2(1)) - int64_t(v2(0)) * int64_t(v1(1));
                    if (cross > 0) {
                        // This has to be a convex right angle. There is no better next line.
                        i_next = it->second;
                        break;
                    }
                }
            }
            line_processed[i_next] = true;
            i_line_current = i_next;
            poly.points.push_back(lines[i_line_current].b);
        }
    end_of_poly:
        out.push_back(std::move(poly));
    }

    // 3) Scale the polygons back into world, shrink slightly and remove collinear points.
    for (Polygon &poly : out) {
        for (Point &p : poly.points) {
#if 0
            p.x() = (p.x() + 1) * pixel_size + left_bottom.x();
            p.y() = (p.y() + 1) * pixel_size + left_bottom.y();
#else
            p *= pixel_size;
            p += left_bottom;
#endif
        }
        // Shrink the contour slightly, so if the same contour gets discretized and simplified again, one will get the same result.
        // Remove collinear points.
        Points pts;
        pts.reserve(poly.points.size());
        for (size_t j = 0; j < poly.points.size(); ++ j) {
            size_t j0 = (j == 0) ? poly.points.size() - 1 : j - 1;
            size_t j2 = (j + 1 == poly.points.size()) ? 0 : j + 1;
            Point  v  = poly.points[j2] - poly.points[j0];
            if (v(0) != 0 && v(1) != 0) {
                // This is a corner point. Copy it to the output contour.
                Point p = poly.points[j];
                p(1) += (v(0) < 0) ? - offset : offset;
                p(0) += (v(1) > 0) ? - offset : offset;
                pts.push_back(p);
            } 
        }
        poly.points = std::move(pts);
    }
    return out;
}
#endif // SUPPORT_USE_AGG_RASTERIZER

PrintObjectSupportMaterial::PrintObjectSupportMaterial(const PrintObject *object, const SlicingParameters &slicing_params) :
    m_print_config          (&object->print()->config()),
    m_object_config         (&object->config()),
    m_slicing_params        (slicing_params),
    m_support_params        (*object)
{
}

// Using the std::deque as an allocator.
inline SupportGeneratorLayer& layer_allocate(
    std::deque<SupportGeneratorLayer> &layer_storage, 
    SupporLayerType      layer_type)
{ 
    layer_storage.push_back(SupportGeneratorLayer());
    layer_storage.back().layer_type = layer_type;
    return layer_storage.back();
}

inline SupportGeneratorLayer& layer_allocate(
    std::deque<SupportGeneratorLayer> &layer_storage,
    tbb::spin_mutex                                 &layer_storage_mutex,
    SupporLayerType      layer_type)
{ 
    layer_storage_mutex.lock();
    layer_storage.push_back(SupportGeneratorLayer());
    SupportGeneratorLayer *layer_new = &layer_storage.back();
    layer_storage_mutex.unlock();
    layer_new->layer_type = layer_type;
    return *layer_new;
}

inline void layers_append(SupportGeneratorLayersPtr &dst, const SupportGeneratorLayersPtr &src)
{
    dst.insert(dst.end(), src.begin(), src.end());
}

// Support layer that is covered by some form of dense interface.
static constexpr const std::initializer_list<SupporLayerType> support_types_interface {
    SupporLayerType::RaftInterface, SupporLayerType::BottomContact, SupporLayerType::BottomInterface, SupporLayerType::TopContact, SupporLayerType::TopInterface
};

// Forward declarations for belt floor helpers (defined later in this file).
// belt_floor_surface_polygon is declared in SupportCommon.hpp (non-static,
// shared with TreeSupport.cpp).

static Polygons belt_floor_valid_region_polygon(
    const SlicingParameters &slicing_params, const PrintConfig &print_config,
    const PrintObject &object, coordf_t print_z);
static void trim_support_layers_by_belt_floor(
    const SlicingParameters &slicing_params, const PrintConfig &print_config,
    const PrintObject &object, SupportGeneratorLayersPtr &support_layers);

// Support blockers per object layer: blocker volumes and painted blocker facets, grown a little as for the overhangs
// (SupportAnnotations). Empty when the object has none.
static std::vector<Polygons> support_blockers_per_object_layer(const PrintObject &object)
{
    std::vector<Polygons> blockers = object.slice_support_blockers();
    object.project_and_append_custom_facets(false, EnforcerBlockerType::BLOCKER, blockers);
    for (Polygons &blocker : blockers)
        if (! blocker.empty())
            blocker = expand(union_(blocker), float(1000. * SCALED_EPSILON));
    return blockers;
}

// Overhang of the object layer `upper` over the object below it (`below`, clipped), as something support holds up:
// slivers of sloped walls narrower than a width are no overhang, and neither is what a support blocker covers on
// `upper` (the user asked for no support there; detect_overhangs() never made a top contact for it).
static Polygons object_overhang_to_hold(
    const PrintObject &object, const Layer &upper, const Polygons &below, const BoundingBox &bbox,
    const std::vector<Polygons> &blockers, coordf_t width)
{
    Polygons overhang = diff(ClipperUtils::clip_clipper_polygons_with_subject_bbox(to_polygons(upper.lslices), bbox), below);
    const size_t idx = upper.id() - object.slicing_parameters().raft_layers();
    if (! overhang.empty() && idx < blockers.size() && ! blockers[idx].empty())
        overhang = diff(overhang, ClipperUtils::clip_clipper_polygons_with_subject_bbox(blockers[idx], bbox));
    return opening(overhang, float(0.5 * scale_(width)));
}

// Part of a triangle between two z planes, projected to XY: at most 5 points, collinear for a vertical triangle.
static Points triangle_slab_projection(const std::array<Vec3d, 3> &triangle, const double z_lo, const double z_hi)
{
    boost::container::static_vector<Vec3d, 8> in(triangle.begin(), triangle.end()), out;
    for (const bool lower : { true, false }) {
        const double z = lower ? z_lo : z_hi;
        out.clear();
        for (size_t i = 0; i < in.size(); ++ i) {
            const Vec3d &a = in[i];
            const Vec3d &b = in[(i + 1) % in.size()];
            const bool   a_inside = lower ? a.z() >= z : a.z() <= z;
            const bool   b_inside = lower ? b.z() >= z : b.z() <= z;
            if (a_inside)
                out.emplace_back(a);
            if (a_inside != b_inside)
                out.emplace_back(a + (b - a) * ((z - a.z()) / (b.z() - a.z())));
        }
        in = out;
        if (in.empty())
            break;
    }
    Points points;
    points.reserve(in.size());
    for (const Vec3d &v : in)
        points.emplace_back(Point(scale_(v.x()), scale_(v.y())));
    return points;
}

// A face painted as support blocker gets no support at all: none holding it up, none standing on it, none beside it.
// Stock applies the paint to overhang detection only (the overhang under a painted down-facing face makes no top
// contact); support made for anything else still goes where the footprint of its column takes it. Case (2026-12-11,
// Body81: 13 holes through walls and webs painted all around, snug): 8 of them printed with interface filament inside,
// bottom contact + interface layers standing on the painted hole floor, interface against the painted sides and under
// the painted ceiling, all of it part of the support of the unpainted bore the hole opens into (one island through the
// hole, so drop_support_islands_without_support_above() keeps it), or of the footprint snug's closing carries across
// the wall. Paint on an up-facing or vertical face did nothing at all.
// Returns per object layer where support may not be (empty vector: nothing painted):
// - under a painted down-facing face, down to the first object surface below it,
// - above a painted up-facing face, up to the first object surface above it: support standing on the face would touch
//   it, and a column cannot start in the air above it, so whatever stood there goes as a whole,
// - within `clearance` (XY) of a painted face of any orientation, in the layers the face passes and one layer below
//   and above them.
// The zones are cut out of every support layer (trim_support_layers_by_blocked_zones()), and an object overhang inside
// one makes no top contact and holds nothing up (append_support_blocked_zones()): on Body81 one painted hole goes on
// as an unpainted, narrower bore 0.6 mm long that opens into a slot; the roof of that section is an overhang of its
// own, and with the support layers cut alone its support stayed as a stub in the slot in front of the hole's mouth,
// holding up those 0.6 mm. An unpainted overhang that reaches farther from the paint than the clearance keeps its
// support beyond the clearance (same part: the narrower bore, about 2 mm long, behind the mirrored painted hole).
// Blocker volumes (modifier meshes) are not part of this: they act on overhang detection only, as before.
static std::vector<Polygons> support_blocked_zones(const PrintObject &object, const coordf_t clearance)
{
    const auto             layers = object.layers();
    std::vector<Polygons>  down(layers.size()), up(layers.size());
    std::vector<Polylines> outlines(layers.size());
    bool                   painted = false;
    const Transform3d      object_trafo = object.trafo_sliced();
    for (const ModelVolume *mv : object.model_object()->volumes) {
        if (! mv->is_model_part())
            continue;
        const indexed_triangle_set facets = mv->supported_facets.get_facets_strict(*mv, EnforcerBlockerType::BLOCKER);
        if (facets.indices.empty())
            continue;
        const Transform3d tr     = object_trafo * mv->get_matrix();
        const double      mirror = tr.linear().determinant() > 0. ? 1. : -1.;
        for (const auto &indices : facets.indices) {
            std::array<Vec3d, 3> triangle;
            for (int i = 0; i < 3; ++ i)
                triangle[i] = tr * facets.vertices[indices(i)].cast<double>();
            const Vec3d  normal = (triangle[1] - triangle[0]).cross(triangle[2] - triangle[0]);
            const double length = normal.norm();
            if (length == 0.)
                continue;
            // Faces within about half a degree of vertical cast no shadow.
            const double nz    = mirror * normal.z() / length;
            const double z_min = std::min({ triangle[0].z(), triangle[1].z(), triangle[2].z() });
            const double z_max = std::max({ triangle[0].z(), triangle[1].z(), triangle[2].z() });
            // Layers are sliced at slice_z, the middle of their slab, in the frame of trafo_sliced().
            auto it = std::lower_bound(layers.begin(), layers.end(), z_min - EPSILON,
                [](const Layer *layer, const double z) { return layer->slice_z + 0.5 * layer->height < z; });
            bool   first    = true;
            size_t last_idx = layers.size();
            for (; it != layers.end(); ++ it) {
                const Layer &layer = **it;
                const double lo    = layer.slice_z - 0.5 * layer.height - EPSILON;
                const double hi    = layer.slice_z + 0.5 * layer.height + EPSILON;
                if (lo > z_max)
                    break;
                Points points = triangle_slab_projection(triangle, lo, hi);
                if (points.size() < 2)
                    continue;
                const size_t idx = size_t(it - layers.begin());
                painted = true;
                if (points.size() >= 3 && std::abs(nz) > 0.01) {
                    Polygon polygon(points);
                    if (! polygon.is_counter_clockwise())
                        polygon.reverse();
                    (nz < 0. ? down : up)[idx].emplace_back(std::move(polygon));
                }
                // Outlines are grown as lines, so the part of a vertical face (no area in projection) counts as well.
                points.emplace_back(points.front());
                // One layer below the face as well: a bead there lies against the lowest edge of a painted hole.
                if (first && idx > 0)
                    outlines[idx - 1].emplace_back(points);
                first = false;
                outlines[idx].emplace_back(std::move(points));
                last_idx = idx;
            }
            // And one layer above.
            if (last_idx + 1 < layers.size())
                outlines[last_idx + 1].emplace_back(Polyline(outlines[last_idx].back()));
        }
    }
    if (! painted)
        return {};

    std::vector<Polygons> zones(layers.size());
    // A shadow passes the object layer by layer; what the object covers ends there. The sliced contours are not the
    // painted mesh's (XY contour / hole compensation, elephant foot compensation: up to ~0.1 mm), so the cut leaves
    // strips along wall faces. Strips narrower than twice this are that noise, not shadow: they would otherwise run
    // down the wall below a painted hole and, grown by the clearance, notch the support beside the wall. Only the
    // zone loses them; the running shadow keeps every strip, so that the shadow of a steep face (a thin strip per
    // layer) adds up.
    const float sliver = float(scale_(0.125));
    Polygons    shadow;
    for (size_t idx = layers.size(); idx -- > 0;) {
        if (! shadow.empty()) {
            shadow = diff(shadow, layers[idx]->lslices);
            zones[idx] = opening(shadow, sliver);
        }
        if (! down[idx].empty())
            shadow = union_(shadow, down[idx]);
    }
    shadow.clear();
    for (size_t idx = 0; idx < layers.size(); ++ idx) {
        if (! shadow.empty()) {
            shadow = diff(shadow, layers[idx]->lslices);
            polygons_append(zones[idx], opening(shadow, sliver));
        }
        if (! up[idx].empty())
            shadow = union_(shadow, up[idx]);
    }

    const float delta = float(scale_(clearance));
    tbb::parallel_for(tbb::blocked_range<size_t>(0, layers.size()),
        [&zones, &down, &up, &outlines, delta](const tbb::blocked_range<size_t> &range) {
            for (size_t idx = range.begin(); idx < range.end(); ++ idx) {
                Polygons zone = std::move(zones[idx]);
                polygons_append(zone, down[idx]);
                polygons_append(zone, up[idx]);
                if (! zone.empty())
                    zone = expand(union_(zone), delta);
                if (! outlines[idx].empty())
                    polygons_append(zone, offset(outlines[idx], delta, jtSquare, 0., etOpenSquare));
                zones[idx] = union_(zone);
            }
        });
    return zones;
}

// Held area of a support layer with its top at print_z: held_below (see generate()) of the lowest object layer starting
// at or above print_z, the overhangs of the object above that support holds up at this height. Empty if none.
// Read only, safe to call in parallel.
static const Polygons& support_held_area(const PrintObject &object, const std::vector<Polygons> &held_below, const coordf_t print_z)
{
    static const Polygons empty;
    const auto layers = object.layers();
    auto it = std::lower_bound(layers.begin(), layers.end(), print_z - EPSILON,
        [](const Layer *layer, const coordf_t z) { return layer->bottom_z() < z; });
    const size_t idx = size_t(it - layers.begin());
    return idx < held_below.size() ? held_below[idx] : empty;
}

// Minimum area of a piece inside the held area for the piece to count as holding up an overhang.
static const double support_held_min_area = 0.05;

// `polygons` without `zone`, and without what the cut leaves narrower than `min_width` beside the zone: the whole
// piece (support: it would print as a stray single line), or only its part within `min_width` of the zone (overhangs:
// the strip of a sloped wall is thin all along and only passes the zone).
// Whole pieces: a piece reaching `held` (support_held_area()) by support_held_min_area or more is kept, as in the
// minimum-width trim (trim_support_layers_by_object()): it holds up an overhang of the part. Case (2026-12-21, Body97,
// painted holes in the wall beside the 0.55 mm base strip at Y 53.76 under a sloped wall at z 63.6): the strip, kept
// by the minimum-width trim, was dropped as a whole on layers 35-37 (z 7.0-7.4), beside the zones of the holes, and
// layer 39 (z 7.8) printed on air.
static Polygons diff_blocked_zone(const Polygons &polygons, const Polygons &zone, const float min_width, const bool whole_pieces,
    const Polygons *held = nullptr)
{
    Polygons out = diff(polygons, zone);
    if (min_width > 0.f && ! out.empty())
        if (Polygons thin = diff(out, opening(out, 0.5f * min_width)); ! thin.empty()) {
            const Polygons near_zone = offset(zone, min_width + float(SCALED_EPSILON));
            if (whole_pieces) {
                const double min_held = support_held_min_area * sqr(scale_(1.));
                ExPolygons   drop;
                for (ExPolygon &piece : union_ex(thin))
                    if (! intersection(near_zone, piece).empty() &&
                        (held == nullptr || held->empty() || area(intersection(*held, piece)) < min_held))
                        drop.emplace_back(std::move(piece));
                if (! drop.empty())
                    out = diff(out, drop);
            } else if (thin = intersection(thin, near_zone); ! thin.empty())
                out = diff(out, thin);
        }
    return out;
}

// Support blockers per object layer (overhang detection, what counts as held up) with the zones added.
static void append_support_blocked_zones(std::vector<Polygons> &blockers, const std::vector<Polygons> &zones)
{
    if (blockers.size() < zones.size())
        blockers.resize(zones.size());
    for (size_t idx = 0; idx < zones.size(); ++ idx)
        if (! zones[idx].empty()) {
            polygons_append(blockers[idx], zones[idx]);
            blockers[idx] = union_(blockers[idx]);
        }
}

// XY clearance of support from a face painted as support blocker: the base gap, and no less than an interface line
// (the interface gap may be 0).
static coordf_t support_blocked_zone_clearance(const SupportParameters &support_params)
{
    return std::max<coordf_t>(support_params.gap_xy, support_params.support_material_interface_flow.width());
}

// Cut the zones of support_blocked_zones() out of support layers: each support layer loses the zones of the object
// layers it shares height with. Raft layers are left as they are. Per list, pieces narrower than `min_width` that the
// cut leaves next to a zone are dropped as well (they would print as stray single lines), except pieces holding up an
// overhang of the part (held_below, see diff_blocked_zone()).
static void trim_support_layers_by_blocked_zones(
    const PrintObject &object, const std::vector<Polygons> &zones, const coordf_t raft_contact_top_z,
    const std::vector<Polygons> &held_below, std::initializer_list<std::pair<SupportGeneratorLayersPtr*, coordf_t>> lists)
{
    const auto layers = object.layers();
    assert(zones.size() == layers.size());
    for (const std::pair<SupportGeneratorLayersPtr*, coordf_t> &list : lists) {
        SupportGeneratorLayersPtr &support_layers   = *list.first;
        const float                min_width_scaled = float(scale_(list.second));
        tbb::parallel_for(tbb::blocked_range<size_t>(0, support_layers.size()),
            [&object, &zones, &layers, &support_layers, raft_contact_top_z, min_width_scaled, &held_below](const tbb::blocked_range<size_t> &range) {
                for (size_t idx = range.begin(); idx < range.end(); ++ idx) {
                    SupportGeneratorLayer *support_layer = support_layers[idx];
                    if (support_layer == nullptr || support_layer->polygons.empty() || support_layer->print_z < raft_contact_top_z + EPSILON)
                        continue;
                    BoundingBox bbox = get_extents(support_layer->polygons);
                    bbox.offset(scale_(1.) + 2 * coord_t(min_width_scaled));
                    Polygons zone;
                    auto it = std::lower_bound(layers.begin(), layers.end(), support_layer->bottom_print_z() + EPSILON,
                        [](const Layer *layer, const coordf_t z) { return layer->print_z <= z; });
                    for (; it != layers.end() && (*it)->bottom_z() < support_layer->print_z - EPSILON; ++ it)
                        if (const Polygons &layer_zone = zones[size_t(it - layers.begin())]; ! layer_zone.empty())
                            polygons_append(zone, ClipperUtils::clip_clipper_polygons_with_subject_bbox(layer_zone, bbox));
                    if (zone.empty())
                        continue;
                    const Polygons held = ClipperUtils::clip_clipper_polygons_with_subject_bbox(
                        support_held_area(object, held_below, support_layer->print_z), bbox);
                    support_layer->polygons = diff_blocked_zone(support_layer->polygons, zone, min_width_scaled, true, &held);
                    for (std::unique_ptr<Polygons> *extra : { &support_layer->contact_polygons, &support_layer->overhang_polygons, &support_layer->enforcer_polygons })
                        if (*extra != nullptr && ! (*extra)->empty())
                            **extra = diff(**extra, zone);
                }
            });
    }
}

// A bottom contact is the interface pad laid on an object's top surface where the projected support column lands. The
// projection is wider than the support finally printed above it (it is trimmed by the object only, not by the XY gap,
// and its grid outline can step past a thin wall), and the base above may be trimmed further (base XY gap, minimum
// width). With the interface XY gap smaller than the base gap, the pad keeps those parts: a one-layer ring of interface
// filament on the top surface with nothing standing on it. Keep only the part of each pad within reach of support on
// the layer directly above it; reach is measured around the object at the pad's layer, never across it.
static void drop_bottom_contacts_without_support_above(
    const PrintObject &object, const SupportParameters &support_params, SupportGeneratorLayersPtr &bottom_contacts,
    std::initializer_list<const SupportGeneratorLayersPtr*> layers_above, const std::vector<Polygons> &blockers)
{
    // How far a pad legitimately reaches past the support above it: the pad was grown by a support width from where the
    // column touches, sits at the interface gap while the layer above may keep up to the base gap, and dense line ends
    // and the base sheath sit half a width inside their regions.
    const coordf_t width = std::max(support_params.support_material_flow.width(), support_params.support_material_interface_flow.width());
    const coordf_t reach = std::abs(support_params.gap_xy - support_params.gap_xy_interface) + 1.5 * width;
    // Grow in steps thinner than a single wall, so the reach goes around walls, not through them.
    const coordf_t step  = 0.1;
    const int      steps = int(std::ceil(reach / step));
    tbb::parallel_for(tbb::blocked_range<size_t>(0, bottom_contacts.size()),
        [&](const tbb::blocked_range<size_t> &range) {
            for (size_t idx = range.begin(); idx < range.end(); ++ idx) {
                SupportGeneratorLayer *contact = bottom_contacts[idx];
                if (contact == nullptr || contact->polygons.empty())
                    continue;
                BoundingBox bbox = get_extents(contact->polygons);
                bbox.offset(scale_(reach + width));
                Polygons above;
                for (const SupportGeneratorLayersPtr *layers : layers_above)
                    for (const SupportGeneratorLayer *other : *layers)
                        if (other != nullptr && ! other->polygons.empty() &&
                            other->bottom_z < contact->print_z + EPSILON && other->print_z > contact->print_z + EPSILON)
                            polygons_append(above, ClipperUtils::clip_clipper_polygons_with_subject_bbox(other->polygons, bbox));
                Polygons obstacles;
                if (const Layer *object_layer = object.get_layer_at_printz(contact->print_z, EPSILON); object_layer != nullptr) {
                    obstacles = ClipperUtils::clip_clipper_polygons_with_subject_bbox(to_polygons(object_layer->lslices), bbox);
                    // Where the gap to an overhang is a single layer, the top contact was trimmed away by this pad
                    // (trim_top_contacts_by_bottom_contacts) and the object itself rests on it: overhangs of the object
                    // layer above count as support above. Slivers of sloped walls narrower than a width are no overhang,
                    // and neither is a blocked one.
                    if (const Layer *upper = object_layer->upper_layer; upper != nullptr)
                        polygons_append(above, object_overhang_to_hold(object, *upper, obstacles, bbox, blockers, width));
                }
                if (above.empty()) {
                    contact->polygons.clear();
                    continue;
                }
                Polygons area = union_(above);
                for (int i = 0; i < steps; ++ i) {
                    area = expand(area, float(scale_(step)));
                    if (! obstacles.empty())
                        area = diff(area, obstacles);
                }
                contact->polygons = intersection(contact->polygons, area);
            }
        });
}

// A support island with nothing above it holds nothing up: no support layer within reach on the layer directly above,
// and no overhang of the object there. Case: a column narrower than support_base_min_width is dropped from the base,
// but the bottom interface layers at its foot were carved out of the base before that trim and stay, pads of interface
// filament on the top surface the column would have landed on (2026-12-08, Body6: Normal support expansion carries the
// support of side holes 1 mm out of the hole ends into an open bore; 3 pads on 3 layers on the floor 40 layers below,
// nothing between). Same with the base itself (2026-12-11, Body79 on a 3-layer raft: the expansion carries the support
// of a window in a side wall 1 mm out past the wall face; the column under that lip goes down beside the wall to the
// raft, the min-width trim drops it where the wall leans out close to it and keeps its foot where the wall stands back,
// 7 layers of base filament on the raft with nothing above). Interface, base interface and base layers are checked
// together, top down, so a stack of such layers goes as a whole; the bottom contact under it is then taken by
// drop_bottom_contacts_without_support_above(). Raft layers are left as they are. Whole islands only: an island with
// anything above it is left as it is (expansion lips past a top contact, grid outlines).
// An overhang a support blocker covers holds nothing up either (2026-12-11, Body79: a blocker painted on a 1.5 x 0.75 mm
// slot through a 1.3 mm wall; the window above the slot is supported, snug's closing (2 mm) carries that column's
// footprint across the wall down to the slot floor, a bottom contact + 3 interface layers fill the slot up to its blocked
// ceiling, and the ceiling, counted as object overhang, kept them).
static void drop_support_islands_without_support_above(
    const PrintObject &object, const SupportParameters &support_params, const coordf_t raft_contact_top_z,
    std::initializer_list<SupportGeneratorLayersPtr*> droppable,
    std::initializer_list<const SupportGeneratorLayersPtr*> layers_above, const std::vector<Polygons> &blockers)
{
    const coordf_t width = std::max(support_params.support_material_flow.width(), support_params.support_material_interface_flow.width());
    const coordf_t reach = std::abs(support_params.gap_xy - support_params.gap_xy_interface) + 1.5 * width;
    SupportGeneratorLayersPtr top_down;
    for (SupportGeneratorLayersPtr *layers : droppable)
        for (SupportGeneratorLayer *layer : *layers)
            if (layer != nullptr && ! layer->polygons.empty() && layer->print_z > raft_contact_top_z + EPSILON)
                top_down.emplace_back(layer);
    std::stable_sort(top_down.begin(), top_down.end(), [](const SupportGeneratorLayer *l, const SupportGeneratorLayer *r) { return l->print_z > r->print_z; });
    for (SupportGeneratorLayer *layer : top_down) {
        BoundingBox bbox = get_extents(layer->polygons);
        bbox.offset(scale_(reach + width));
        auto directly_above = [layer](const SupportGeneratorLayer *other) {
            return other != nullptr && other != layer && ! other->polygons.empty() &&
                   other->bottom_z < layer->print_z + EPSILON && other->print_z > layer->print_z + EPSILON;
        };
        Polygons above;
        // Droppable layers above this one were processed already.
        for (const SupportGeneratorLayersPtr *layers : droppable)
            for (const SupportGeneratorLayer *other : *layers)
                if (directly_above(other))
                    polygons_append(above, ClipperUtils::clip_clipper_polygons_with_subject_bbox(other->polygons, bbox));
        for (const SupportGeneratorLayersPtr *layers : layers_above)
            for (const SupportGeneratorLayer *other : *layers)
                if (directly_above(other))
                    polygons_append(above, ClipperUtils::clip_clipper_polygons_with_subject_bbox(other->polygons, bbox));
        // The object resting on this layer counts as well; slivers of sloped walls narrower than a width are no overhang,
        // and neither is an overhang a support blocker covers.
        if (const Layer *object_layer = object.get_layer_at_printz(layer->print_z, EPSILON); object_layer != nullptr)
            if (const Layer *upper = object_layer->upper_layer; upper != nullptr)
                polygons_append(above, object_overhang_to_hold(object, *upper,
                    ClipperUtils::clip_clipper_polygons_with_subject_bbox(to_polygons(object_layer->lslices), bbox), bbox, blockers, width));
        if (above.empty()) {
            layer->polygons.clear();
            continue;
        }
        above = expand(union_(above), float(scale_(reach)));
        Polygons kept;
        bool     dropped = false;
        for (const ExPolygon &island : union_ex(layer->polygons)) {
            Polygons island_polygons = to_polygons(island);
            if (intersection(island_polygons, above).empty())
                dropped = true;
            else
                polygons_append(kept, std::move(island_polygons));
        }
        if (dropped)
            layer->polygons = std::move(kept);
    }
}

// Mirror of drop_support_islands_without_support_above(): support with nothing below it, neither support nor the part it
// would rest on across the bottom Z distance, is printed on air. The min-width trim (trim_support_layers_by_object())
// decides each support layer alone: the Normal support expansion margin of a column, hanging past a ledge, runs down
// beside the part's wall as a thin strip, is dropped where it runs next to the wall and kept where the wall steps back.
// Case (2026-12-20, Body97, 3-layer raft, expansion 1 mm, base XY gap 0.5, support_base_min_width 1.0): layer 50
// (z 10.0) printed a 0.55 mm base strip at the top of a ledge, the strip dropped on layers 34-49 beside the wall below;
// the same with the top rings of thin tubes down round bores (z 18.6 / 62.8) and interface lips past the ends of slot
// walls. Contacts, interface, base interface and base layers are checked together, bottom up, so a removal carries up
// to the layers standing on it; bottom contacts rest on the part and count as support below. Layers on the raft top or
// on the plate, and raft layers, are left as they are (the raft is generated from them later). Support that holds up
// an overhang of the part (held_below, without the expansion margin) is never removed: interface bridging wall to wall
// in a narrow slot under a ceiling stays.
static void drop_support_without_support_below(
    const PrintObject &object, const SupportParameters &support_params, const SlicingParameters &slicing_params,
    const std::vector<Polygons> &held_below, std::initializer_list<SupportGeneratorLayersPtr*> droppable,
    const SupportGeneratorLayersPtr &bottom_contacts)
{
    const float    tol      = float(scale_(std::max(support_params.support_material_flow.width(), support_params.support_material_interface_flow.width())));
    const double   min_held = support_held_min_area * sqr(scale_(1.));
    const coordf_t floor_z  = slicing_params.has_raft() ? slicing_params.raft_contact_top_z : 0.;
    // Every layer that may be below, and the layers checked.
    SupportGeneratorLayersPtr all, bottom_up;
    for (SupportGeneratorLayersPtr *layers : droppable)
        for (SupportGeneratorLayer *layer : *layers)
            if (layer != nullptr && ! layer->polygons.empty()) {
                all.emplace_back(layer);
                if (layer->bottom_z > floor_z + EPSILON)
                    bottom_up.emplace_back(layer);
            }
    for (SupportGeneratorLayer *layer : bottom_contacts)
        if (layer != nullptr && ! layer->polygons.empty())
            all.emplace_back(layer);
    std::stable_sort(bottom_up.begin(), bottom_up.end(), [](const SupportGeneratorLayer *l, const SupportGeneratorLayer *r) { return l->print_z < r->print_z; });
    const auto object_layers = object.layers();
    for (SupportGeneratorLayer *layer : bottom_up) {
        if (layer->polygons.empty())
            continue;
        BoundingBox bbox = get_extents(layer->polygons);
        bbox.offset(scale_(2.));
        // Support layers spanning the plane just under this one (layers below it were processed already), and the part
        // it rests on across the bottom Z distance.
        Polygons below;
        for (const SupportGeneratorLayer *other : all)
            if (other != layer && ! other->polygons.empty() &&
                other->bottom_z < layer->bottom_z - EPSILON && other->print_z > layer->bottom_z - EPSILON)
                polygons_append(below, ClipperUtils::clip_clipper_polygons_with_subject_bbox(other->polygons, bbox));
        auto it = std::lower_bound(object_layers.begin(), object_layers.end(), layer->bottom_z - slicing_params.gap_object_support - EPSILON,
            [](const Layer *object_layer, const coordf_t z) { return object_layer->print_z < z; });
        for (; it != object_layers.end() && (*it)->print_z <= layer->bottom_z + EPSILON; ++ it)
            polygons_append(below, ClipperUtils::clip_clipper_polygons_with_subject_bbox(to_polygons((*it)->lslices), bbox));
        // Without slivers narrower than 0.1 mm: the trims leave zero-area slivers along cut edges (Body97, z 18.4: one of
        // 6e-6 mm2 at the outer edge of a base strip cut away by the base XY gap), which, grown by tol, held up a 0.4 mm
        // base line hanging 0.3-0.6 mm past the edge of the part's top on the layer above (z 18.6).
        below = opening(below, float(scale_(0.05)));
        const Polygons held = ClipperUtils::clip_clipper_polygons_with_subject_bbox(support_held_area(object, held_below, layer->print_z), bbox);
        Polygons remove = below.empty() ? layer->polygons : diff(layer->polygons, expand(below, tol));
        if (! remove.empty() && ! held.empty())
            remove = diff(remove, held);
        if (remove.empty())
            continue;
        Polygons polygons = diff(layer->polygons, remove);
        // And the slivers the cut leaves along its edge, unless they hold up an overhang.
        if (Polygons thin = diff(polygons, opening(polygons, 0.5f * tol)); ! thin.empty()) {
            const Polygons near_removed = expand(remove, tol);
            ExPolygons     drop;
            for (ExPolygon &piece : union_ex(thin))
                if (! intersection(near_removed, piece).empty() && (held.empty() || area(intersection(held, piece)) < min_held))
                    drop.emplace_back(std::move(piece));
            if (! drop.empty()) {
                polygons = diff(polygons, drop);
                polygons_append(remove, to_polygons(drop));
            }
        }
        layer->polygons = std::move(polygons);
        for (std::unique_ptr<Polygons> *extra : { &layer->contact_polygons, &layer->overhang_polygons, &layer->enforcer_polygons })
            if (*extra != nullptr && ! (*extra)->empty())
                **extra = diff(**extra, remove);
    }
}

// Opening cuts of one base layer (see cut_support_base_into_blocks()): the bands across the openings of the part, the union
// of the object slices beside the layer, near the layer's support (original).
static Polygons support_base_opening_bands(const Polygons &part, const Polygons &original, const coordf_t width, const coordf_t gap)
{
    // Round offsets, with arcs within 0.03 mm.
    const double arc_tolerance = scale_(0.03);
    const float  r             = float(scale_(0.5 * width));
    const float  g             = float(scale_(gap));
    const float  d             = float(scale_(0.3 * width));
    const float  touch         = float(scale_(0.02));
    BoundingBox  bbox          = get_extents(original);
    bbox.merge(get_extents(part));
    const Polygons domain { bbox.inflated(scale_(width + gap + 1.)).polygon() };
    const Polygons free_space = diff(domain, part);
    // Where the centre of the circle can be.
    const ExPolygons rooms = diff_ex(domain, offset(part, r, jtRound, arc_tolerance));
    if (rooms.empty())
        return {};
    std::vector<double> areas;
    areas.reserve(rooms.size());
    for (const ExPolygon &room : rooms)
        areas.emplace_back(room.area());
    std::vector<size_t> order(rooms.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&areas](const size_t a, const size_t b) { return areas[a] > areas[b]; });

    Polygons bands;
    // Union of the band reach of the rooms done so far.
    Polygons done;
    for (const size_t idx : order) {
        const ExPolygon &room       = rooms[idx];
        Polygons         band_reach = offset(room, r + g, jtRound, arc_tolerance);
        if (intersection(band_reach, original).empty())
            continue;
        const Polygons territory = offset(room, r, jtRound, arc_tolerance);
        const Polygons deep      = offset(room, r + d, jtRound, arc_tolerance);
        for (const ExPolygon &behind : diff_ex(free_space, territory)) {
            const Polygons behind_polygons = to_polygons(behind);
            const Polygons band            = intersection(behind_polygons, band_reach);
            if (band.empty() || intersection(band, original).empty())
                continue;
            // Nothing deeper than d behind the edge: a concave corner or a dimple, not an opening.
            if (diff(behind_polygons, deep).empty())
                continue;
            // Band pieces on the far side of a wall thinner than the gap do not touch the territory.
            Polygons kept;
            for (const ExPolygon &piece : union_ex(band)) {
                Polygons piece_polygons = to_polygons(piece);
                if (! intersection(expand(piece_polygons, touch, jtRound, arc_tolerance), territory).empty())
                    polygons_append(kept, std::move(piece_polygons));
            }
            if (kept.empty())
                continue;
            if (! done.empty())
                kept = diff(kept, done);
            polygons_append(bands, std::move(kept));
        }
        done = done.empty() ? std::move(band_reach) : union_(done, band_reach);
    }
    return bands;
}

// Orca patch: support base blocks (support_base_block_size, support_base_block_gap).
// Stock fills each base layer as one lattice with one wall loop round each island, so the base filament prints as a
// single piece, a closed shell round the part wherever support surrounds it, which only comes off by breaking it
// (2026-12-12, Body81, snug, ASA base under a HIPS interface: the base is one piece on 265 of its 435 layers above the
// raft and a closed ring round part material on 181). Here the base (intermediate) layers are cut by a grid of gaps
// into blocks. The grid is the same on every layer, so each block is a column of its own with its own wall loop,
// standing on the raft or on a bottom interface and carrying the interface layers, which stay whole and bridge the
// gaps. The raft stays whole, and so does the flange on the plate when there is no raft.
// The grid follows the support pattern angle and divides the footprint of all the base layers evenly: no block is
// wider than the block size, and the footprint's own edges cut no slivers. A piece smaller than the minimum area (a square
// of support_base_block_min_size % of the block size) would be a thin column of its own: it gets back a stretch of gap
// it shares with a neighbouring piece and so stays part of that neighbour's block. Pieces pair up: in a round each small
// piece, in the order of the grid cells it lies in, takes the stretch it shares the most of (within 1 mm, the neighbour
// earliest in that order), and the two pieces it joins are settled for the round; rounds go on until no small piece has
// a stretch left to take. Given back all at once (the first build), the pieces of a strip thinner than minimum area /
// block length all took their gaps back and the strip was never cut, and a thin ring round the part closed again. A
// stretch counts only when the join can print: both pieces border it over more than a support line width (the sheath
// runs half a width inside the outline, so a narrower neck prints as two pieces), and it lies between two different
// pieces (a stretch with one piece on both sides would only close a ring).
// Opening cuts (support_base_opening_width), with or without the grid: where the part's outline has a gap that a circle
// of the opening width does not fit through, support inside the part and support outside it meet in that gap and print
// as one piece, which does not come away without breaking. Such an opening gets a gap of the block gap width across it
// on every base layer, following the part's slices beside that layer. The places the circle's centre can reach split
// into rooms; a room's territory is all the circle covers from there. Free space behind the territory's edge lies on
// the far side of an opening, and so does a pocket reaching deeper than 0.3 of the opening width behind such a gap.
// The gap goes in a band of the gap width just behind the territory's edge. Free space nowhere deeper than 0.3 of the
// opening width behind the edge is a concave corner of the part or a dimple, not an opening, and gets no cut. Where a
// wall of the part is thinner than the gap, the band reaches through it; only the band pieces that touch the territory
// are kept. Rooms go largest first, and a room does not cut where an earlier room's band could reach, so an opening in
// a thin wall, where two territories overlap, is cut once. A piece smaller than the minimum area (15 % of a square of
// the opening width when the block size is 0) gets back a stretch of grid gap when one that can join it is beside it, on its own side of
// the opening cuts only: where a grid gap crosses an opening cut, the gap beyond the cut is not the piece's to get. With
// only an opening cut beside it, it keeps the cut, or the support inside the part and the support outside it would be one
// piece again: it gets the cut back on one layer in every 2 mm of height, a tie one layer thick that holds the thin column
// steady while printing and snaps when the pieces are pulled apart. A piece under 4 % of that square is no column at
// all and gets the cut back on every layer. With blocks and their minimum size on (2026-12-13, Boone's pick: merge
// across rather than keep a column under the minimum standing alone), such a piece gets back, on every layer, a stretch
// of opening cut that joins it to one piece across the opening: the cut beside it, less what lies within the cut's reach
// of any third piece (the largest such stretch; the join has to print, and the two pieces are settled for the round, as
// for grid stretches); the rest of the opening cut stays.
static void cut_support_base_into_blocks(
    const PrintObject &object, const SupportParameters &support_params, const bool has_raft, const coordf_t raft_contact_top_z,
    SupportGeneratorLayersPtr &intermediate_layers)
{
    const coordf_t size          = support_params.base_block_size;
    const coordf_t gap           = support_params.base_block_gap;
    const coordf_t opening_width = support_params.base_opening_width;
    if (gap <= 0. || (size <= 0. && opening_width <= 0.))
        return;
    SupportGeneratorLayersPtr layers;
    for (SupportGeneratorLayer *layer : intermediate_layers)
        if (layer != nullptr && ! layer->polygons.empty() &&
            (has_raft ? layer->print_z > raft_contact_top_z + EPSILON : layer->bottom_z > EPSILON))
            layers.emplace_back(layer);
    if (layers.empty())
        return;

    const coord_t gap_scaled = coord_t(scale_(gap));
    Polygons      gaps;
    Polygons      between_x;
    Polygons      between_y;
    // The grid in the frame of the support pattern: cell index along x of a point = floor((x - cell_lo[0]) / cell_pitch[0]).
    const double  angle   = double(support_params.base_angle);
    const bool    rotated = std::abs(angle) > EPSILON;
    double        cell_lo[2]    { 0., 0. };
    double        cell_pitch[2] { 1., 1. };
    if (size > 0.) {
        BoundingBox  bbox;
        for (const SupportGeneratorLayer *layer : layers)
            if (rotated) {
                Polygons polygons = layer->polygons;
                polygons_rotate(polygons, - angle);
                bbox.merge(get_extents(polygons));
            } else
                bbox.merge(get_extents(layer->polygons));
        const coord_t margin = coord_t(scale_(1.));
        // Gaps at constant x (strips along y), or at constant y.
        auto strips = [&bbox, &cell_lo, &cell_pitch, size, gap, gap_scaled, margin](const bool along_y) {
            const coord_t lo     = along_y ? bbox.min.x() : bbox.min.y();
            const coord_t extent = (along_y ? bbox.max.x() : bbox.max.y()) - lo;
            const int     count  = std::max(1, int(std::ceil((double(extent) * SCALING_FACTOR + gap) / (size + gap) - EPSILON)));
            const double  width  = (double(extent) - double(count - 1) * double(gap_scaled)) / double(count);
            cell_lo[along_y ? 0 : 1]    = double(lo);
            cell_pitch[along_y ? 0 : 1] = std::max(1., width + double(gap_scaled));
            Polygons      out;
            for (int i = 1; i < count; ++ i) {
                const coord_t a = lo + coord_t(std::round(double(i) * width + double(i - 1) * double(gap_scaled)));
                const coord_t b = a + gap_scaled;
                if (along_y)
                    out.emplace_back(Polygon{ Point(a, bbox.min.y() - margin), Point(b, bbox.min.y() - margin),
                                              Point(b, bbox.max.y() + margin), Point(a, bbox.max.y() + margin) });
                else
                    out.emplace_back(Polygon{ Point(bbox.min.x() - margin, a), Point(bbox.max.x() + margin, a),
                                              Point(bbox.max.x() + margin, b), Point(bbox.min.x() - margin, b) });
            }
            return out;
        };
        const Polygons strips_x = strips(true);
        const Polygons strips_y = strips(false);
        if (strips_x.empty() && strips_y.empty()) {
            if (opening_width <= 0.)
                return;
        } else {
            gaps = union_(strips_x, strips_y);
            // Stretches of gap between two blocks: without the crossings, so that a stretch borders one block on each side.
            between_x = diff(strips_x, strips_y);
            between_y = diff(strips_y, strips_x);
            if (rotated) {
                polygons_rotate(gaps, angle);
                polygons_rotate(between_x, angle);
                polygons_rotate(between_y, angle);
            }
        }
    }
    const bool has_grid = ! gaps.empty();

    // With blocks: a square of the minimum block size (support_base_block_min_size % of the block size; 0 = none).
    const double min_area = size > 0. ? sqr(scale_(support_params.base_block_min_size)) : 0.15 * sqr(scale_(opening_width));
    // With blocks and the minimum on: a small piece with only an opening cut beside it is merged across the opening.
    const bool   merge_across = size > 0. && min_area > 0.;
    // A stretch of gap beside a piece lies within the gap width of it.
    const float  reach    = float(gap_scaled) + float(scale_(0.02));
    // A stretch given back is grown by this, so no hairline of gap stays between it and the two blocks.
    const float  overlap  = float(scale_(0.01));
    const float  hair     = float(scale_(0.005));
    // Opening cuts: a piece under this area is no column at all and always gets its cut back.
    const double   tiny_area   = 0.04 * sqr(scale_(size > 0. ? size : opening_width));
    // Opening cuts: height from one tie of a small piece to the next.
    const coordf_t tie_spacing = 2.;
    // Grid stretches: how far a probe round a stretch reaches into the pieces beside it, and the length a piece has to
    // border a stretch along for the join to print (the sheath runs half a line width inside the outline).
    const float    probe       = float(scale_(0.05));
    const double   probe_depth = double(probe) - double(hair);
    const double   join_length = scale_(support_params.support_material_flow.width() + 0.1);
    const float    half_width  = float(0.5 * support_params.support_material_flow.scaled_width());
    const double   touch_length = scale_(0.05);
    // Stretches within this of the longest one beside a piece count as equally long.
    const double   length_tolerance = scale_(1.);
    // Without a grid (opening cuts only) the rounds stay as they were.
    const int      max_rounds = has_grid ? 100 : 3;
    // Grid cell of a point: (row, column) in the frame of the grid.
    auto cell_of = [rotated, angle, &cell_lo, &cell_pitch](const Point &p) {
        double x = double(p.x());
        double y = double(p.y());
        if (rotated) {
            const double c = std::cos(- angle), s = std::sin(- angle);
            const double rx = c * x - s * y;
            y = s * x + c * y;
            x = rx;
        }
        return std::make_pair(int(std::floor((y - cell_lo[1]) / cell_pitch[1])), int(std::floor((x - cell_lo[0]) / cell_pitch[0])));
    };
    tbb::parallel_for(tbb::blocked_range<size_t>(0, layers.size()),
        [&object, &layers, &gaps, &between_x, &between_y, &cell_of, has_grid, merge_across, opening_width, gap, min_area, tiny_area, tie_spacing, reach, overlap, hair,
         probe, probe_depth, join_length, half_width, touch_length, length_tolerance, max_rounds](const tbb::blocked_range<size_t> &range) {
            for (size_t idx = range.begin(); idx < range.end(); ++ idx) {
                SupportGeneratorLayer &layer    = *layers[idx];
                const Polygons         original = union_(layer.polygons);
                // The one layer in every tie_spacing of height that holds a multiple of it.
                const bool             tie_layer = std::floor((layer.print_z + EPSILON) / tie_spacing) != std::floor((layer.bottom_z + EPSILON) / tie_spacing);
                Polygons stretches_x;
                Polygons stretches_y;
                if (has_grid) {
                    stretches_x = intersection(between_x, original);
                    stretches_y = intersection(between_y, original);
                }
                Polygons bands;
                if (opening_width > 0.) {
                    // The part beside this layer: the slices of every object layer overlapping it in z (object layers by print_z).
                    const auto object_layers = object.layers();
                    auto       it            = std::partition_point(object_layers.begin(), object_layers.end(),
                        [&layer](const Layer *object_layer) { return object_layer->print_z <= layer.bottom_z + EPSILON; });
                    Polygons part;
                    for (; it != object_layers.end() && (*it)->print_z - (*it)->height < layer.print_z - EPSILON; ++ it)
                        polygons_append(part, to_polygons((*it)->lslices));
                    if (! part.empty())
                        bands = support_base_opening_bands(union_(part), original, opening_width, gap);
                }
                // Stretches of opening cut.
                Polygons stretches_o;
                if (! bands.empty())
                    stretches_o = intersection(bands, original);
                if (stretches_x.empty() && stretches_y.empty() && stretches_o.empty())
                    continue;
                // Cut with the whole strips, which run past the layer's outline: cut with the strips clipped to the outline,
                // two blocks stay one polygon wherever a gap leaves the outline, joined by a seam of no width.
                Polygons cut    = bands.empty() ? gaps : union_(gaps, bands);
                Polygons blocks = diff(original, cut);
                // The support on each side of the opening cuts. A stretch of grid gap is given back on the piece's own side
                // only: where a grid gap runs into an opening cut, the gap beyond the cut lies between blocks on the other
                // side of the opening, and given back together with the crossing it would join the two sides.
                ExPolygons sides;
                if (has_grid && ! stretches_o.empty())
                    sides = diff_ex(original, bands);
                for (int round = 0; round < max_rounds; ++ round) {
                    Polygons given_back;
                    // Shrunk by a hair, so that pieces touching along a line count as separate pieces. With a grid, a piece that
                    // prints as several (parts joined by a neck narrower than a line, which the sheath does not cross) counts as
                    // the pieces it prints as, and a fleck that prints as nothing is no piece (as a piece too small to be a
                    // column it would get the opening cut beside it back and join support inside and outside the part).
                    ExPolygons pieces;
                    for (ExPolygon &piece : offset_ex(blocks, - hair)) {
                        if (has_grid) {
                            ExPolygons printed = union_ex(opening(to_polygons(piece), half_width));
                            if (printed.size() != 1) {
                                append(pieces, std::move(printed));
                                continue;
                            }
                        }
                        pieces.emplace_back(std::move(piece));
                    }
                    std::vector<size_t> small;
                    for (size_t i = 0; i < pieces.size(); ++ i)
                        if (pieces[i].area() < min_area)
                            small.emplace_back(i);
                    if (small.empty())
                        break;
                    std::vector<Polygons>         piece_polygons(pieces.size());
                    std::vector<BoundingBox>      piece_bboxes(pieces.size());
                    // Order of the pieces: by the grid cell of their centroid, then by area, so that the same pieces
                    // pair up from layer to layer.
                    std::vector<std::tuple<int, int, double>> keys(pieces.size());
                    for (size_t i = 0; i < pieces.size(); ++ i) {
                        piece_polygons[i] = to_polygons(pieces[i]);
                        piece_bboxes[i]   = get_extents(pieces[i]);
                        if (has_grid) {
                            const auto cell = cell_of(pieces[i].contour.centroid());
                            keys[i] = { cell.first, cell.second, pieces[i].area() };
                        }
                    }
                    auto key_less = [&keys](const size_t a, const size_t b) { return keys[a] < keys[b] || (keys[a] == keys[b] && a < b); };
                    if (has_grid)
                        std::sort(small.begin(), small.end(), key_less);
                    std::vector<char> settled(pieces.size(), 0);
                    for (const size_t i : small) {
                        if (settled[i])
                            continue;
                        const ExPolygon &piece  = pieces[i];
                        const Polygons  &piece_own = piece_polygons[i];
                        const Polygons   within = expand(piece_own, reach + hair);
                        ExPolygons       candidates;
                        if (sides.empty()) {
                            candidates = intersection_ex(stretches_x, within);
                            append(candidates, intersection_ex(stretches_y, within));
                        } else {
                            Polygons own;
                            for (const ExPolygon &side : sides) {
                                Polygons side_polygons = to_polygons(side);
                                if (! intersection(side_polygons, piece_own).empty())
                                    polygons_append(own, std::move(side_polygons));
                            }
                            const Polygons within_own = intersection(within, own);
                            candidates = intersection_ex(stretches_x, within_own);
                            append(candidates, intersection_ex(stretches_y, within_own));
                        }
                        // Grid stretches that can join the piece to another piece, each with the pieces it borders.
                        const ExPolygon    *best          = nullptr;
                        std::vector<size_t> best_touched;
                        bool                any_joining   = false;
                        if (! candidates.empty()) {
                            struct Option { const ExPolygon *stretch; double length; size_t neighbour; std::vector<size_t> touched; };
                            std::vector<Option> options;
                            for (const ExPolygon &candidate : candidates) {
                                const Polygons    probed = expand(to_polygons(candidate), probe);
                                const BoundingBox probed_bbox = get_extents(probed);
                                const double      length = area(intersection(probed, piece_own)) / probe_depth;
                                if (length < join_length)
                                    continue;
                                double              far_length = 0.;
                                size_t              neighbour  = size_t(-1);
                                std::vector<size_t> touched;
                                for (size_t j = 0; j < pieces.size(); ++ j) {
                                    if (j == i || ! probed_bbox.overlap(piece_bboxes[j]))
                                        continue;
                                    const double l = area(intersection(probed, piece_polygons[j])) / probe_depth;
                                    if (l > touch_length)
                                        touched.emplace_back(j);
                                    if (l > far_length) {
                                        far_length = l;
                                        neighbour  = j;
                                    }
                                }
                                // A stretch with this piece on both sides would only close a ring.
                                if (far_length < join_length)
                                    continue;
                                any_joining = true;
                                if (std::any_of(touched.begin(), touched.end(), [&settled](const size_t j) { return settled[j] != 0; }))
                                    continue;
                                options.push_back({ &candidate, length, neighbour, std::move(touched) });
                            }
                            double longest = 0.;
                            for (const Option &option : options)
                                longest = std::max(longest, option.length);
                            const Option *chosen = nullptr;
                            for (const Option &option : options)
                                if (option.length >= longest - length_tolerance && (chosen == nullptr || key_less(option.neighbour, chosen->neighbour)))
                                    chosen = &option;
                            if (chosen != nullptr) {
                                best         = chosen->stretch;
                                best_touched = chosen->touched;
                            }
                        }
                        // Only an opening cut beside the piece (no stretch of grid gap that joins it to another piece): given
                        // back, support inside the part and support outside it are one piece again. The piece keeps the cut
                        // and gets it back on the tie layers only; a piece too small to be a column at all gets it back on
                        // every layer.
                        // With blocks and their minimum size on, the piece is merged across the opening instead (Boone's pick,
                        // 2026-12-13): on every layer it gets back a stretch of opening cut beside it that joins it to one
                        // other piece, and the two pieces are settled for the round; the rest of the opening cut stays. A
                        // stretch is the opening cut beside the piece without what lies within the reach of any third piece:
                        // given back whole, it reached past the crossing of a grid gap to the block beside the neighbour
                        // and came within 0.04 mm of it (Body6, blocks 6, layers 71-92). Narrowed instead to where it faces
                        // the neighbour, it joined nothing where the opening cut runs beside a grid gap and meets the
                        // neighbour only at its end (Body6, a 1.5 mm wide column on layer 74). The join has to print, as
                        // for grid stretches; of the stretches that join, the largest. A piece too small to be a column at
                        // all that has no such stretch gets the largest stretch beside it back, as without blocks.
                        ExPolygons                       opening_joins;
                        std::vector<std::vector<size_t>> opening_touched;
                        bool opening_stretch = false;
                        bool opening_join    = false;
                        if (best == nullptr && ! any_joining && ! stretches_o.empty() && merge_across) {
                            candidates = intersection_ex(stretches_o, within);
                            bool waiting = false;
                            // Length along which a stretch borders this piece, and the other pieces it borders.
                            auto borders = [&](const Polygons &stretch, std::vector<std::pair<size_t, double>> &others) {
                                const Polygons    probed      = expand(stretch, probe);
                                const BoundingBox probed_bbox = get_extents(probed);
                                others.clear();
                                for (size_t j = 0; j < pieces.size(); ++ j)
                                    if (j != i && probed_bbox.overlap(piece_bboxes[j]))
                                        if (const double l = area(intersection(probed, piece_polygons[j])) / probe_depth; l > touch_length)
                                            others.emplace_back(j, l);
                                return area(intersection(probed, piece_own)) / probe_depth;
                            };
                            std::vector<std::pair<size_t, double>> others;
                            for (const ExPolygon &candidate : candidates) {
                                const Polygons candidate_polygons = to_polygons(candidate);
                                if (borders(candidate_polygons, others) < join_length)
                                    continue;
                                const std::vector<std::pair<size_t, double>> neighbours = others;
                                // Pieces near the stretch (its bounding box grown by the reach).
                                BoundingBox near_bbox = get_extents(candidate_polygons);
                                near_bbox.offset(coord_t(reach + hair));
                                for (const auto &[j, l] : neighbours) {
                                    if (l < join_length)
                                        continue;
                                    // The stretch without what lies within the reach of any other piece: it joins the piece
                                    // to j alone and keeps the cut's width from every other piece.
                                    Polygons others_zone;
                                    for (size_t k = 0; k < pieces.size(); ++ k)
                                        if (k != i && k != j && near_bbox.overlap(piece_bboxes[k]))
                                            polygons_append(others_zone, expand(piece_polygons[k], reach + hair));
                                    for (ExPolygon &stretch : union_ex(others_zone.empty() ? candidate_polygons : diff(candidate_polygons, others_zone))) {
                                        const Polygons stretch_polygons = to_polygons(stretch);
                                        if (borders(stretch_polygons, others) < join_length)
                                            continue;
                                        auto it = std::find_if(others.begin(), others.end(), [j = j](const auto &o) { return o.first == j; });
                                        if (it == others.end() || it->second < join_length)
                                            continue;
                                        std::vector<size_t> touched;
                                        for (const auto &o : others)
                                            touched.emplace_back(o.first);
                                        if (std::any_of(touched.begin(), touched.end(), [&settled](const size_t k) { return settled[k] != 0; })) {
                                            waiting = true;
                                            continue;
                                        }
                                        opening_joins.emplace_back(std::move(stretch));
                                        opening_touched.emplace_back(std::move(touched));
                                    }
                                }
                            }
                            double best_area = 0.;
                            for (size_t k = 0; k < opening_joins.size(); ++ k)
                                if (const double join_area = opening_joins[k].area(); join_area > best_area) {
                                    best_area    = join_area;
                                    best         = &opening_joins[k];
                                    best_touched = opening_touched[k];
                                }
                            opening_stretch = true;
                            opening_join    = best != nullptr;
                            if (best == nullptr && ! waiting && piece.area() < tiny_area)
                                for (const ExPolygon &candidate : candidates)
                                    if (const double candidate_area = candidate.area(); candidate_area > best_area) {
                                        best_area = candidate_area;
                                        best      = &candidate;
                                    }
                        } else if (best == nullptr && ! any_joining && ! stretches_o.empty() && (tie_layer || piece.area() < tiny_area)) {
                            double best_area = 0.;
                            candidates = intersection_ex(stretches_o, within);
                            for (const ExPolygon &candidate : candidates)
                                if (const double candidate_area = candidate.area(); candidate_area > best_area) {
                                    best_area = candidate_area;
                                    best      = &candidate;
                                }
                            opening_stretch = true;
                        }
                        if (best != nullptr) {
                            Polygons grown = expand(to_polygons(*best), overlap);
                            // A stretch of grid gap grows into the two blocks beside it, not into an opening cut it ends at.
                            if (! opening_stretch && ! sides.empty())
                                grown = diff(grown, bands);
                            polygons_append(given_back, std::move(grown));
                            if (! opening_stretch || opening_join) {
                                // Joined: both pieces are settled for this round.
                                settled[i] = 1;
                                for (const size_t j : best_touched)
                                    settled[j] = 1;
                            }
                        }
                    }
                    if (given_back.empty())
                        break;
                    cut         = diff(cut, given_back);
                    stretches_x = diff(stretches_x, given_back);
                    stretches_y = diff(stretches_y, given_back);
                    if (! stretches_o.empty())
                        stretches_o = diff(stretches_o, given_back);
                    blocks      = diff(original, cut);
                }
                layer.polygons = std::move(blocks);
            }
        });
}

// Orca patch: base block minimum size, widening (support_base_block_min_size).
// The cut leaves no block under the minimum where a neighbour can take it in, but a support column can be thinner than
// that before any cut (2026-12-12, Body95, blocks 6: two free-standing columns of 1.3 x 2.1 mm, 1.1-1.4 mm2, 50 layers tall
// on the raft, made by stock Orca). Each island of a base layer above the raft (above the plate layer without a raft) that
// is under the minimum area as it prints (a neck narrower than a support line splits an island) is grown in steps of
// 0.1 mm until it reaches it, by at most the minimum size, only where:
// - it is no nearer the part than the base keeps (the base trim, object_trimming_polygons() with the base gap) and is
//   outside the painted blocker zones, on this layer and on every layer below: what is added on a layer is added on every
//   intermediate layer below it as well, down to the raft (the raft is laid out from the widened bases) or the plate, or
//   down to a layer that has base under all of it already (Body95, layer 63: the small end of a thin strip standing on a
//   large island), so nothing added hangs in the air or stands on the part;
// - no part is above it within the top interface stack and the top Z distance: no base filament right under the part
//   without the interface between;
// - it keeps the block gap from the other base islands, on this layer and the layers below, that are not under the
//   minimum themselves, and does not overlap interface or contact support on those layers (Body95: the columns' top
//   layers stand against a bottom interface stack on the part; kept the block gap from it, they had no room at all).
// Left as they are: islands standing on the part (part below more than half of them on a lower layer: they start on a
// bottom contact).
// What the growth pushes into spaces narrower than a support line is taken off again. Layers go top down, so a column is
// widened at its top and the layers below take over the widened footprint.
template<typename BaseTrimming>
static void widen_small_support_columns(
    const PrintObject &object, const SupportParameters &support_params, const bool has_raft, const coordf_t raft_contact_top_z,
    const coordf_t top_stack_height, const std::vector<Polygons> &blocked, BaseTrimming &&base_trimming,
    SupportGeneratorLayersPtr &intermediate_layers, std::initializer_list<const SupportGeneratorLayersPtr*> other_lists)
{
    const coordf_t min_size = support_params.base_block_min_size;
    if (support_params.base_block_size <= 0. || min_size <= 0.)
        return;
    const double min_area = sqr(scale_(min_size));
    // Islands as they print: the sheath runs half a line width inside the outline, so a neck narrower than a line splits
    // an island in two (Body95: a column's top layers are the tip of a large island, joined to it by such a neck).
    const float  half_line = float(0.5 * support_params.support_material_flow.scaled_width());
    auto printed_islands = [half_line](const Polygons &polygons) { return union_ex(opening(polygons, half_line)); };
    SupportGeneratorLayersPtr base;
    for (SupportGeneratorLayer *layer : intermediate_layers)
        if (layer != nullptr)
            base.emplace_back(layer);
    std::stable_sort(base.begin(), base.end(), [](const SupportGeneratorLayer *l, const SupportGeneratorLayer *r) { return l->print_z < r->print_z; });
    // The layers the blocks cut.
    auto checked = [has_raft, raft_contact_top_z](const SupportGeneratorLayer &layer) {
        return has_raft ? layer.print_z > raft_contact_top_z + EPSILON : layer.bottom_z > EPSILON;
    };
    // Nothing under the minimum: nothing to do.
    std::vector<BoundingBox> small_boxes(base.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, base.size()),
        [&base, &small_boxes, &checked, &printed_islands, min_area](const tbb::blocked_range<size_t> &range) {
            for (size_t idx = range.begin(); idx < range.end(); ++ idx) {
                const SupportGeneratorLayer &layer = *base[idx];
                if (layer.polygons.empty() || ! checked(layer))
                    continue;
                for (const ExPolygon &island : printed_islands(layer.polygons))
                    if (island.area() < min_area)
                        small_boxes[idx].merge(get_extents(island));
            }
        });
    BoundingBox roi;
    for (const BoundingBox &box : small_boxes)
        if (box.defined)
            roi.merge(box);
    if (! roi.defined)
        return;
    const coordf_t gap        = support_params.base_block_gap;
    const float    gap_scaled = float(scale_(gap));
    // Everything that matters to a column lies within this of it.
    const coord_t  reach      = coord_t(scale_(min_size + gap + 0.5));
    roi.offset(reach + coord_t(scale_(1.)));

    // Per base layer, within the region of interest: where the base may not be (base trim, blocker zones), the part, the
    // other support (interface, contacts) and the islands of all support.
    const auto object_layers = object.layers();
    auto object_layers_in = [&object_layers](const coordf_t bottom_z, const coordf_t print_z) {
        auto begin = std::partition_point(object_layers.begin(), object_layers.end(),
            [bottom_z](const Layer *object_layer) { return object_layer->print_z <= bottom_z + EPSILON; });
        auto end = begin;
        while (end != object_layers.end() && (*end)->bottom_z() < print_z - EPSILON)
            ++ end;
        return std::make_pair(begin, end);
    };
    struct Islands {
        // As they print.
        ExPolygons               islands;
        std::vector<double>      areas;
        std::vector<BoundingBox> boxes;
        // Reaches the edge of the region of interest: its area there says nothing.
        std::vector<char>        cut_off;
    };
    auto islands_of = [&printed_islands](const Polygons &polygons, const BoundingBox &clip) {
        Islands out;
        out.islands = printed_islands(ClipperUtils::clip_clipper_polygons_with_subject_bbox(polygons, clip));
        BoundingBox inner = clip;
        inner.offset(- coord_t(scale_(0.01)));
        for (const ExPolygon &island : out.islands) {
            out.areas.emplace_back(island.area());
            out.boxes.emplace_back(get_extents(island));
            out.cut_off.emplace_back(! inner.contains(out.boxes.back()));
        }
        return out;
    };
    std::vector<Polygons> forbidden(base.size());
    std::vector<Polygons> part(base.size());
    std::vector<Polygons> others(base.size());
    std::vector<Islands>  islands(base.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, base.size()),
        [&](const tbb::blocked_range<size_t> &range) {
            for (size_t idx = range.begin(); idx < range.end(); ++ idx) {
                const SupportGeneratorLayer &layer = *base[idx];
                if (layer.print_z > raft_contact_top_z + EPSILON || ! has_raft)
                    forbidden[idx] = ClipperUtils::clip_clipper_polygons_with_subject_bbox(base_trimming(layer), roi);
                const auto [begin, end] = object_layers_in(layer.bottom_z, layer.print_z);
                for (auto it = begin; it != end; ++ it) {
                    polygons_append(part[idx], ClipperUtils::clip_clipper_polygons_with_subject_bbox(to_polygons((*it)->lslices), roi));
                    if (const size_t object_idx = size_t(it - object_layers.begin()); object_idx < blocked.size() && ! blocked[object_idx].empty())
                        polygons_append(forbidden[idx], ClipperUtils::clip_clipper_polygons_with_subject_bbox(blocked[object_idx], roi));
                }
                for (const SupportGeneratorLayersPtr *list : other_lists)
                    for (const SupportGeneratorLayer *other : *list)
                        if (other != nullptr && ! other->polygons.empty() &&
                            other->bottom_z < layer.print_z - EPSILON && other->print_z > layer.bottom_z + EPSILON)
                            polygons_append(others[idx], ClipperUtils::clip_clipper_polygons_with_subject_bbox(other->polygons, roi));
                if (! others[idx].empty())
                    others[idx] = union_(others[idx]);
                islands[idx] = islands_of(layer.polygons, roi);
            }
        });
    // Bottom up: forbidden on this layer or any layer below; part on any layer below.
    std::vector<Polygons> part_below(base.size());
    for (size_t idx = 1; idx < base.size(); ++ idx) {
        if (! forbidden[idx - 1].empty())
            forbidden[idx] = union_(forbidden[idx], forbidden[idx - 1]);
        part_below[idx] = part[idx - 1].empty() ? part_below[idx - 1] :
                          part_below[idx - 1].empty() ? union_(part[idx - 1]) : union_(part_below[idx - 1], part[idx - 1]);
    }

    const float  step      = float(scale_(0.1));
    const int    max_steps = int(std::ceil(min_size / 0.1 - EPSILON));
    const float  thin      = float(scale_(0.5 * support_params.support_material_flow.width()));
    const double no_gain   = sqr(scale_(0.01));
    size_t       widened = 0, short_of_room = 0, on_part = 0;
    // What was added on the layers above, added on every layer below.
    Polygons     carry;
    for (size_t idx = base.size(); idx -- > 0;) {
        SupportGeneratorLayer &layer = *base[idx];
        if (! carry.empty()) {
            Polygons merged = union_(layer.polygons, carry);
            // Where a patch comes nearer the base of this layer than the block gap without joining it, the slit between them
            // would cut slivers off both (Body81, blocks 10: a 1.2 x 1.3 mm column on 30 layers): closed, where the base may
            // be on this layer and below and with no part above within the interface stack, and carried down with the patch.
            Polygons fill = intersection(diff(closing(merged, 0.5f * gap_scaled), merged), expand(carry, gap_scaled));
            if (! fill.empty() && ! forbidden[idx].empty())
                fill = diff(fill, forbidden[idx]);
            if (! fill.empty()) {
                Polygons above;
                const auto [begin, end] = object_layers_in(layer.print_z, layer.print_z + top_stack_height);
                for (auto it = begin; it != end; ++ it)
                    polygons_append(above, to_polygons((*it)->lslices));
                if (! above.empty())
                    fill = diff(fill, expand(union_(above), float(scale_(support_params.gap_xy))));
            }
            if (! fill.empty()) {
                merged = union_(merged, fill);
                carry  = union_(carry, fill);
            }
            // A patch added above that this layer has base under all over stands on it and goes no further down. Others go
            // on whole: cut back to what is not under them yet, a column narrower below would leave slivers inside them.
            Polygons carried;
            for (ExPolygon &patch : union_ex(carry))
                if (area(diff(to_polygons(patch), layer.polygons)) > sqr(scale_(0.1)))
                    polygons_append(carried, to_polygons(std::move(patch)));
            layer.polygons = std::move(merged);
            carry          = std::move(carried);
        }
        if (layer.polygons.empty() || ! checked(layer))
            continue;
        const ExPolygons layer_islands = printed_islands(layer.polygons);
        if (std::none_of(layer_islands.begin(), layer_islands.end(), [min_area](const ExPolygon &island) { return island.area() < min_area; }))
            continue;
        // The part above, within the top interface stack and the top Z distance.
        Polygons above;
        {
            const auto [begin, end] = object_layers_in(layer.print_z, layer.print_z + top_stack_height);
            for (auto it = begin; it != end; ++ it)
                polygons_append(above, ClipperUtils::clip_clipper_polygons_with_subject_bbox(to_polygons((*it)->lslices), roi));
            if (! above.empty())
                above = expand(union_(above), float(scale_(support_params.gap_xy)));
        }
        Polygons added;
        for (const ExPolygon &island : layer_islands) {
            const double island_area = island.area();
            if (island_area >= min_area)
                continue;
            const Polygons own     = to_polygons(island);
            BoundingBox    own_box = get_extents(own);
            if (! roi.contains(own_box))
                continue;
            // Mostly over the part: it starts on a bottom contact. (Body95: the columns' top layers reach a little over a
            // ledge of the part beside them.)
            if (! part_below[idx].empty() && area(intersection(own, part_below[idx])) > 0.5 * island_area) {
                ++ on_part;
                continue;
            }
            BoundingBox reach_box = own_box;
            reach_box.offset(reach);
            Polygons blocked_here = ClipperUtils::clip_clipper_polygons_with_subject_bbox(forbidden[idx], reach_box);
            polygons_append(blocked_here, ClipperUtils::clip_clipper_polygons_with_subject_bbox(above, reach_box));
            // Other base islands not under the minimum, on this layer as it is now and on the layers below.
            Polygons obstacles;
            auto add_obstacles = [&obstacles, &own, &own_box, &reach_box, min_area](const Islands &candidates) {
                for (size_t i = 0; i < candidates.islands.size(); ++ i) {
                    if (! candidates.boxes[i].overlap(reach_box) || (candidates.areas[i] < min_area && ! candidates.cut_off[i]))
                        continue;
                    const Polygons other = to_polygons(candidates.islands[i]);
                    // The column's own island.
                    if (candidates.boxes[i].overlap(own_box) && ! intersection(other, own).empty())
                        continue;
                    polygons_append(obstacles, ClipperUtils::clip_clipper_polygons_with_subject_bbox(other, reach_box));
                }
            };
            {
                Polygons now = layer.polygons;
                polygons_append(now, added);
                BoundingBox clip = reach_box;
                clip.offset(reach);
                add_obstacles(islands_of(now, clip));
            }
            for (size_t below = idx; below -- > 0;)
                add_obstacles(islands[below]);
            if (! obstacles.empty())
                polygons_append(blocked_here, expand(union_(obstacles), gap_scaled));
            // Interface and contact support (not the raft contact, a top contact under the whole part): no overlap. The block
            // gap is between base blocks; base against interface filament is how every column stands.
            for (size_t below = 0; below <= idx; ++ below)
                if (checked(*base[below]))
                    polygons_append(blocked_here, ClipperUtils::clip_clipper_polygons_with_subject_bbox(others[below], reach_box));
            blocked_here = union_(blocked_here);
            // Grow.
            Polygons grown      = own;
            double   grown_area = island_area;
            for (int i = 0; i < max_steps && grown_area < min_area; ++ i) {
                Polygons next = union_(own, opening(diff(expand(grown, step), blocked_here), thin));
                Polygons connected;
                for (ExPolygon &piece : union_ex(next)) {
                    Polygons piece_polygons = to_polygons(std::move(piece));
                    if (! intersection(piece_polygons, own).empty())
                        polygons_append(connected, std::move(piece_polygons));
                }
                const double connected_area = area(connected);
                if (connected_area < grown_area + no_gain)
                    break;
                grown      = std::move(connected);
                grown_area = connected_area;
            }
            if (grown_area < min_area)
                ++ short_of_room;
            if (grown_area <= island_area + no_gain)
                continue;
            ++ widened;
            // The whole widened column goes down, the island's own footprint too where the layers below may have base: a
            // column narrower below would otherwise stand inside the added ring as a thin piece of its own.
            polygons_append(added, idx > 0 && ! forbidden[idx - 1].empty() ? diff(grown, forbidden[idx - 1]) : grown);
        }
        if (! added.empty()) {
            added          = union_(added);
            layer.polygons = union_(layer.polygons, added);
            carry          = carry.empty() ? added : union_(carry, added);
        }
    }
    BOOST_LOG_TRIVIAL(info) << "Support generator - Base block minimum size: " << widened << " columns widened, " << short_of_room <<
        " short of room, " << on_part << " left standing on the part";
}

void PrintObjectSupportMaterial::generate(PrintObject &object)
{
    BOOST_LOG_TRIVIAL(info) << "Support generator - Start";

    coordf_t max_object_layer_height = 0.;
    for (size_t i = 0; i < object.layer_count(); ++ i)
        max_object_layer_height = std::max(max_object_layer_height, object.layers()[i]->height);

    // Layer instances will be allocated by std::deque and they will be kept until the end of this function call.
    // The layers will be referenced by various LayersPtr (of type std::vector<Layer*>)
    SupportGeneratorLayerStorage layer_storage;

    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating top contacts";

    // Per object layer projection of the object below the layer into print bed.
    std::vector<Polygons> buildplate_covered = this->buildplate_covered(object);

    // Determine the top contact surfaces of the support, defined as:
    // contact = overhangs - clearance + margin
    // This method is responsible for identifying what contact surfaces
    // should the support material expose to the object in order to guarantee
    // that it will be effective, regardless of how it's built below.
    // If raft is to be generated, the 1st top_contact layer will contain the 1st object layer silhouette without holes.
    std::vector<Polygons> overhangs_to_hold;
    SupportGeneratorLayersPtr top_contacts = this->top_contact_layers(object, buildplate_covered, layer_storage, overhangs_to_hold);
    if (top_contacts.empty())
        // Nothing is supported, no supports are generated.
        return;

    // Orca patch: per object layer, the area below it that support holds up: the overhangs of this layer and the layers
    // above it projected straight down, each stopped by any part slice between (support_held_area()).
    std::vector<Polygons> held_below(overhangs_to_hold.size());
    for (size_t i = held_below.size(); i -- > 0;) {
        Polygons held;
        if (i + 1 < held_below.size() && ! held_below[i + 1].empty())
            held = diff(held_below[i + 1], object.layers()[i]->lslices);
        polygons_append(held, overhangs_to_hold[i]);
        if (! held.empty())
            held_below[i] = union_(held);
    }

    if (object.print()->canceled())
        return;

#ifdef SLIC3R_DEBUG
    static int iRun = 0;
    iRun ++;
    for (const SupportGeneratorLayer *layer : top_contacts)
        Slic3r::SVG::export_expolygons(
            debug_out_path("support-top-contacts-%d-%lf.svg", iRun, layer->print_z), 
            union_ex(layer->polygons));
#endif /* SLIC3R_DEBUG */

    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating bottom contacts";

    // Determine the bottom contact surfaces of the supports over the top surfaces of the object.
    // Depending on whether the support is soluble or not, the contact layer thickness is decided.
    // layer_support_areas contains the per object layer support areas. These per object layer support areas
    // may get merged and trimmed by this->generate_base_layers() if the support layers are not synchronized with object layers.
    std::vector<Polygons> layer_support_areas;
    SupportGeneratorLayersPtr bottom_contacts = this->bottom_contact_layers_and_layer_support_areas(
        object, top_contacts, buildplate_covered,
        layer_storage, layer_support_areas);

    if (object.print()->canceled())
        return;

#ifdef SLIC3R_DEBUG
    for (size_t layer_id = 0; layer_id < object.layers().size(); ++ layer_id)
        Slic3r::SVG::export_expolygons(
            debug_out_path("support-areas-%d-%lf.svg", iRun, object.layers()[layer_id]->print_z), 
            union_ex(layer_support_areas[layer_id]));
#endif /* SLIC3R_DEBUG */

    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating intermediate layers - indices";

    // Allocate empty layers between the top / bottom support contact layers
    // as placeholders for the base and intermediate support layers.
    // The layers may or may not be synchronized with the object layers, depending on the configuration.
    // For example, a single nozzle multi material printing will need to generate a waste tower, which in turn
    // wastes less material, if there are as little tool changes as possible.
    SupportGeneratorLayersPtr intermediate_layers = this->raft_and_intermediate_support_layers(
        object, bottom_contacts, top_contacts, layer_storage);

    this->trim_support_layers_by_object(object, top_contacts, m_slicing_params.gap_support_object, m_slicing_params.gap_object_support, m_support_params.gap_xy_interface,
        0., this->interface_sharp_tail_gap());
    trim_support_layers_by_belt_floor(m_slicing_params, *m_print_config, object, top_contacts);

#ifdef SLIC3R_DEBUG
    for (const SupportGeneratorLayer *layer : top_contacts)
        Slic3r::SVG::export_expolygons(
            debug_out_path("support-top-contacts-trimmed-by-object-%d-%lf.svg", iRun, layer->print_z),
            union_ex(layer->polygons));
#endif

    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating base layers";

    // Fill in intermediate layers between the top / bottom support contact layers, trim them by the object.
    this->generate_base_layers(object, bottom_contacts, top_contacts, intermediate_layers, layer_support_areas);

#ifdef SLIC3R_DEBUG
    for (SupportGeneratorLayersPtr::const_iterator it = intermediate_layers.begin(); it != intermediate_layers.end(); ++ it)
        Slic3r::SVG::export_expolygons(
            debug_out_path("support-base-layers-%d-%lf.svg", iRun, (*it)->print_z), 
            union_ex((*it)->polygons));
#endif /* SLIC3R_DEBUG */

    BOOST_LOG_TRIVIAL(info) << "Support generator - Trimming top contacts by bottom contacts";

    // Because the top and bottom contacts are thick slabs, they may overlap causing over extrusion 
    // and unwanted strong bonds to the object.
    // Rather trim the top contacts by their overlapping bottom contacts to leave a gap instead of over extruding
    // top contacts over the bottom contacts.
    this->trim_top_contacts_by_bottom_contacts(object, bottom_contacts, top_contacts);


    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating interfaces";

    // Propagate top / bottom contact layers to generate interface layers 
    // and base interface layers (for soluble interface / non souble base only)
	SupportGeneratorLayersPtr empty_layers;
    auto [interface_layers, base_interface_layers] = generate_interface_layers(*m_object_config, m_support_params, bottom_contacts, top_contacts, empty_layers, empty_layers, intermediate_layers, layer_storage);

    // Separate base / interface XY gaps. So far the base and the interfaces carved out of it were trimmed to the smaller gap.
    // Trim region polygons (not toolpaths), so fill and sheath are laid out inside the trimmed outline.
    if (std::abs(m_support_params.gap_xy - m_support_params.gap_xy_interface) > EPSILON) {
        if (m_support_params.gap_xy > m_support_params.gap_xy_interface) {
            BOOST_LOG_TRIVIAL(info) << "Support generator - Trimming base by the base XY gap";
            // Base and base interface (printed with the base filament) keep the base gap. Base fill lines end half a
            // spacing inside the region but are a full width wide: trim by the difference as well, so the edge of the
            // extrusion keeps the gap. Sharp tails keep the base gap too, at least stock's 0.2 mm.
            const coordf_t edge_extra = std::max(0., 0.5 * (m_support_params.support_material_flow.width() -
                std::min(m_support_params.support_material_flow.spacing(), m_support_params.support_material_interface_flow.spacing())));
            this->trim_support_layers_by_object(object, intermediate_layers, m_slicing_params.gap_support_object, m_slicing_params.gap_object_support,
                m_support_params.gap_xy + edge_extra, m_support_params.base_min_width, SharpTailGap::AtLeast, &held_below);
            // The base interface is a dense rectilinear fill with no sheath: its line ends reach the region outline
            // (FillRectilinear's infill overlap, measured up to 0.17 mm past the half-spacing inset), so trim by half a full width.
            this->trim_support_layers_by_object(object, base_interface_layers, m_slicing_params.gap_support_object, m_slicing_params.gap_object_support,
                m_support_params.gap_xy + 0.5 * m_support_params.support_material_flow.width(), m_support_params.base_min_width, SharpTailGap::AtLeast,
                &held_below);
        }
        // Interface layers between a contact (interface gap) and the base (base gap) step evenly from one gap to the other.
        BOOST_LOG_TRIVIAL(info) << "Support generator - Tapering the interface XY gap";
        this->taper_interface_layers_xy_gap(object, top_contacts, bottom_contacts, intermediate_layers, base_interface_layers, interface_layers);
    }

    std::vector<Polygons> blockers = support_blockers_per_object_layer(object);
    // Before the next step, which then takes what the cut leaves with nothing above it. The zones are computed a second
    // time here (top_contact_layers() blocked the overhangs with them); sharing them would take a member.
    const std::vector<Polygons> blocked = support_blocked_zones(object, support_blocked_zone_clearance(m_support_params));
    if (! blocked.empty()) {
        BOOST_LOG_TRIVIAL(info) << "Support generator - Clearing support from painted support blockers";
        const coordf_t interface_width = m_support_params.support_material_interface_flow.width();
        trim_support_layers_by_blocked_zones(object, blocked, m_slicing_params.has_raft() ? m_slicing_params.raft_contact_top_z : 0., held_below,
            { { &top_contacts, interface_width }, { &bottom_contacts, interface_width }, { &interface_layers, interface_width },
              { &base_interface_layers, m_support_params.base_min_width }, { &intermediate_layers, m_support_params.base_min_width } });
        append_support_blocked_zones(blockers, blocked);
    }

    BOOST_LOG_TRIVIAL(info) << "Support generator - Dropping support islands and bottom contacts with no support above";
    {
        drop_support_islands_without_support_above(object, m_support_params,
            m_slicing_params.has_raft() ? m_slicing_params.raft_contact_top_z : 0.,
            { &interface_layers, &base_interface_layers, &intermediate_layers }, { &top_contacts }, blockers);
        drop_bottom_contacts_without_support_above(object, m_support_params, bottom_contacts,
            { &intermediate_layers, &base_interface_layers, &interface_layers, &top_contacts }, blockers);
        BOOST_LOG_TRIVIAL(info) << "Support generator - Dropping support with nothing below";
        drop_support_without_support_below(object, m_support_params, m_slicing_params, held_below,
            { &top_contacts, &interface_layers, &base_interface_layers, &intermediate_layers }, bottom_contacts);
    }

    // Before the raft, which is then laid out from the widened column bases.
    if (m_support_params.base_block_size > 0. && m_support_params.base_block_min_size > 0.) {
        BOOST_LOG_TRIVIAL(info) << "Support generator - Widening support columns under the base block minimum size";
        // The clearance the base keeps from the part (the base trim above, or the trim to the smaller gap).
        const bool     base_gap_larger = m_support_params.gap_xy > m_support_params.gap_xy_interface + EPSILON;
        const coordf_t edge_extra      = std::max(0., 0.5 * (m_support_params.support_material_flow.width() -
            std::min(m_support_params.support_material_flow.spacing(), m_support_params.support_material_interface_flow.spacing())));
        const float        trim_gap   = float(scale_(base_gap_larger ? m_support_params.gap_xy + edge_extra : m_support_params.gap_xy_min()));
        const SharpTailGap sharp_tail = base_gap_larger ? SharpTailGap::AtLeast : this->interface_sharp_tail_gap();
        auto base_trimming = [this, &object, trim_gap, sharp_tail](const SupportGeneratorLayer &layer) {
            size_t idx_object_layer_overlapping = size_t(-1);
            return this->object_trimming_polygons(object, layer, m_slicing_params.gap_support_object, m_slicing_params.gap_object_support,
                trim_gap, idx_object_layer_overlapping, sharp_tail);
        };
        widen_small_support_columns(object, m_support_params, m_slicing_params.has_raft(), m_slicing_params.raft_contact_top_z,
            m_slicing_params.gap_support_object + double(m_support_params.num_top_interface_layers) * max_object_layer_height,
            blocked, base_trimming, intermediate_layers, { &top_contacts, &bottom_contacts, &interface_layers, &base_interface_layers });
    }

    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating raft";

    // If raft is to be generated, the 1st top_contact layer will contain the 1st object layer silhouette with holes filled.
    // There is also a 1st intermediate layer containing bases of support columns.
    // Inflate the bases of the support columns and create the raft base under the object.
    SupportGeneratorLayersPtr raft_layers = generate_raft_base(object, m_support_params, m_slicing_params, top_contacts, interface_layers, base_interface_layers, intermediate_layers, layer_storage);

    if (object.print()->canceled())
        return;

    // After the raft, which is laid out from the uncut column bases.
    if (m_support_params.base_block_gap > 0. && (m_support_params.base_block_size > 0. || m_support_params.base_opening_width > 0.)) {
        BOOST_LOG_TRIVIAL(info) << "Support generator - Cutting the base into blocks and across openings";
        cut_support_base_into_blocks(object, m_support_params, m_slicing_params.has_raft(), m_slicing_params.raft_contact_top_z, intermediate_layers);
    }

#ifdef SLIC3R_DEBUG
    for (const SupportGeneratorLayer *l : interface_layers)
        Slic3r::SVG::export_expolygons(
            debug_out_path("support-interface-layers-%d-%lf.svg", iRun, l->print_z), 
            union_ex(l->polygons));
    for (const SupportGeneratorLayer *l : base_interface_layers)
        Slic3r::SVG::export_expolygons(
            debug_out_path("support-base-interface-layers-%d-%lf.svg", iRun, l->print_z), 
            union_ex(l->polygons));
#endif // SLIC3R_DEBUG

/*
    // Clip with the pillars.
    if (! shape.empty()) {
        this->clip_with_shape(interface, shape);
        this->clip_with_shape(base, shape);
    }
*/

    BOOST_LOG_TRIVIAL(info) << "Support generator - Creating layers";

    trim_support_layers_by_exclusion_volumes(
        object, raft_layers, bottom_contacts, top_contacts, intermediate_layers,
        interface_layers, base_interface_layers);

// For debugging purposes, one may want to show only some of the support extrusions.
//    raft_layers.clear();
//    bottom_contacts.clear();
//    top_contacts.clear();
//    intermediate_layers.clear();
//    interface_layers.clear();

#ifdef SLIC3R_DEBUG
    SupportGeneratorLayersPtr layers_sorted =
#endif // SLIC3R_DEBUG
    generate_support_layers(object, raft_layers, bottom_contacts, top_contacts, intermediate_layers, interface_layers, base_interface_layers);

    BOOST_LOG_TRIVIAL(info) << "Support generator - Generating tool paths";

#if 0 // #ifdef SLIC3R_DEBUG
    {
        size_t layer_id = 0;
        for (int i = 0; i < int(layers_sorted.size());) {
            // Find the last layer with roughly the same print_z, find the minimum layer height of all.
            // Due to the floating point inaccuracies, the print_z may not be the same even if in theory they should.
            int j = i + 1;
            coordf_t zmax = layers_sorted[i]->print_z + EPSILON;
            bool empty = true;
            for (; j < layers_sorted.size() && layers_sorted[j]->print_z <= zmax; ++j)
                if (!layers_sorted[j]->polygons.empty())
                    empty = false;
            if (!empty) {
                export_print_z_polygons_to_svg(
                    debug_out_path("support-%d-%lf-before.svg", iRun, layers_sorted[i]->print_z).c_str(),
                    layers_sorted.data() + i, j - i);
                export_print_z_polygons_and_extrusions_to_svg(
                    debug_out_path("support-w-fills-%d-%lf-before.svg", iRun, layers_sorted[i]->print_z).c_str(),
                    layers_sorted.data() + i, j - i,
                    *object.support_layers()[layer_id]);
                ++layer_id;
            }
            i = j;
        }
    }
#endif /* SLIC3R_DEBUG */

    // Generate the actual toolpaths and save them into each layer.
    generate_support_toolpaths(object.support_layers(), *m_object_config, m_support_params, m_slicing_params, raft_layers, bottom_contacts, top_contacts, intermediate_layers, interface_layers, base_interface_layers);

#ifdef SLIC3R_DEBUG
    {
        size_t layer_id = 0;
        for (int i = 0; i < int(layers_sorted.size());) {
            // Find the last layer with roughly the same print_z, find the minimum layer height of all.
            // Due to the floating point inaccuracies, the print_z may not be the same even if in theory they should.
            int j = i + 1;
            coordf_t zmax = layers_sorted[i]->print_z + EPSILON;
            bool empty = true;
            for (; j < layers_sorted.size() && layers_sorted[j]->print_z <= zmax; ++j)
                if (! layers_sorted[j]->polygons.empty())
                    empty = false;
            if (! empty) {
                export_print_z_polygons_to_svg(
                    debug_out_path("support-%d-%lf.svg", iRun, layers_sorted[i]->print_z).c_str(),
                    layers_sorted.data() + i, j - i);
                export_print_z_polygons_and_extrusions_to_svg(
                    debug_out_path("support-w-fills-%d-%lf.svg", iRun, layers_sorted[i]->print_z).c_str(),
                    layers_sorted.data() + i, j - i,
                    *object.support_layers()[layer_id]);
                ++layer_id;
            }
            i = j;
        }
    }
#endif /* SLIC3R_DEBUG */

    BOOST_LOG_TRIVIAL(info) << "Support generator - End";
}

// Collect all polygons of all regions in a layer with a given surface type.
Polygons collect_region_slices_by_type(const Layer &layer, SurfaceType surface_type)
{
    // 1) Count the new polygons first.
    size_t n_polygons_new = 0;
    for (const LayerRegion *region : layer.regions())
        for (const Surface &surface : region->slices.surfaces)
            if (surface.surface_type == surface_type)
                n_polygons_new += surface.expolygon.holes.size() + 1;
    // 2) Collect the new polygons.
    Polygons out;
    out.reserve(n_polygons_new);
    for (const LayerRegion *region : layer.regions())
        for (const Surface &surface : region->slices.surfaces)
            if (surface.surface_type == surface_type)
                polygons_append(out, surface.expolygon);
    return out;
}

// Belt printer: compute the belt-side half-plane polygon at a given print_z.
// This represents the region where the belt surface exists (the "phantom top surface").
// Support that overlaps with this polygon should terminate with a bottom contact.
// Returns empty if belt floor is not active.
Polygons belt_floor_surface_polygon(
    const SlicingParameters &slicing_params,
    const PrintConfig       &print_config,
    const PrintObject       &object,
    coordf_t                 print_z)
{
    BeltFloorContext ctx;
    if (!ctx.init(slicing_params, print_config))
        return {};
    return ctx.surface_polygon(print_z);
}

// Belt printer: compute the valid-region half-plane polygon at a given print_z.
// This is the region where support is allowed to exist (above the belt).
// Used to clip the downward-propagating support projection.
static Polygons belt_floor_valid_region_polygon(
    const SlicingParameters &slicing_params,
    const PrintConfig       &print_config,
    const PrintObject       &object,
    coordf_t                 print_z)
{
    BeltFloorContext ctx;
    if (!ctx.init(slicing_params, print_config))
        return {};
    return ctx.valid_region_polygon(print_z);
}

// Collect outer contours of all slices of this layer.
// This is useful for calculating the support base with holes filled.
Polygons collect_slices_outer(const Layer &layer)
{
    Polygons out;
    out.reserve(out.size() + layer.lslices.size());
    for (const ExPolygon &expoly : layer.lslices)
        out.emplace_back(expoly.contour);
    return out;
}

struct SupportGridParams {
    SupportGridParams(const PrintObjectConfig &object_config, const Flow &support_material_flow) :
        style(object_config.support_style.value),
        grid_resolution(object_config.support_base_pattern_spacing.value + support_material_flow.spacing()),
        support_angle(Geometry::deg2rad(object_config.support_angle.value)),
        extrusion_width(support_material_flow.spacing()),
        //support_closing_radius(object_config.support_closing_radius.value),
        support_closing_radius(2.0),
        expansion_to_slice(coord_t(support_material_flow.scaled_spacing() / 2 + 5)),
        expansion_to_propagate(-3) {}

    SupportMaterialStyle    style;
    double                  grid_resolution;
    double                  support_angle;
    double                  extrusion_width;
    double                  support_closing_radius;
    coord_t                 expansion_to_slice;
    coord_t                 expansion_to_propagate;
};

class SupportGridPattern
{
public:
    SupportGridPattern(
        // Support islands, to be stretched into a grid. Already trimmed with min(lower_layer_offset, m_gap_xy)
        const Polygons          *support_polygons, 
        // Trimming polygons, to trim the stretched support islands. support_polygons were already trimmed with trimming_polygons.
        const Polygons          *trimming_polygons,
        const SupportGridParams &params) :
        m_style(params.style),
        m_support_polygons(support_polygons), m_trimming_polygons(trimming_polygons),
        m_support_spacing(params.grid_resolution), m_support_angle(params.support_angle),
        m_extrusion_width(params.extrusion_width),
        m_support_material_closing_radius(params.support_closing_radius)
    {
        if (m_style == smsDefault) m_style = smsGrid;
        if (std::set<SupportMaterialStyle>{smsTreeSlim, smsTreeStrong, smsTreeHybrid, smsTreeOrganic}.count(m_style))
            m_style = smsGrid;
        switch (m_style) {
        case smsGrid:
        {
            // Prepare the grid data, it will be reused when extracting support structures.
            if (m_support_angle != 0.) {
                // Create a copy of the rotated contours.
                m_support_polygons_rotated  = *support_polygons;
                m_trimming_polygons_rotated = *trimming_polygons;
                m_support_polygons  = &m_support_polygons_rotated;
                m_trimming_polygons = &m_trimming_polygons_rotated;
                polygons_rotate(m_support_polygons_rotated, - params.support_angle);
                polygons_rotate(m_trimming_polygons_rotated, - params.support_angle);
            }

            // Resolution of the sparse support grid.
            coord_t grid_resolution = coord_t(scale_(m_support_spacing));
            BoundingBox bbox = get_extents(*m_support_polygons);
            bbox.offset(20);
            // Align the bounding box with the sparse support grid.
            bbox.align_to_grid(grid_resolution);

    #ifdef SUPPORT_USE_AGG_RASTERIZER
            m_bbox       = bbox;
            // Oversample the grid to avoid leaking of supports through or around the object walls.
            int extrusion_width_scaled = scale_(params.extrusion_width);
            int oversampling = std::clamp(int(scale_(m_support_spacing) / (extrusion_width_scaled + 100)), 1, 8);
            m_pixel_size = std::max<double>(extrusion_width_scaled + 21, scale_(m_support_spacing / oversampling));
            // Add one empty column / row boundaries.
            m_bbox.offset(m_pixel_size);
            // Grid size fitting the support polygons plus one pixel boundary around the polygons.
            Vec2i32 grid_size_raw(int(ceil((m_bbox.max.x() - m_bbox.min.x()) / m_pixel_size)),
                                int(ceil((m_bbox.max.y() - m_bbox.min.y()) / m_pixel_size)));
            // Overlay macro blocks of (oversampling x oversampling) over the grid.
            Vec2i32 grid_blocks((grid_size_raw.x() + oversampling - 1 - 2) / oversampling, 
                              (grid_size_raw.y() + oversampling - 1 - 2) / oversampling);
            // and resize the grid to fit the macro blocks + one pixel boundary.
            m_grid_size = grid_blocks * oversampling + Vec2i32(2, 2);
            assert(m_grid_size.x() >= grid_size_raw.x());
            assert(m_grid_size.y() >= grid_size_raw.y());
            m_grid2 = rasterize_polygons(m_grid_size, m_pixel_size, m_bbox.min, *m_support_polygons);

            seed_fill_block(m_grid2, m_grid_size,
                dilate_trimming_region(rasterize_polygons(m_grid_size, m_pixel_size, m_bbox.min, *m_trimming_polygons), m_grid_size),
                grid_blocks, oversampling);

    #ifdef SLIC3R_DEBUG
            {
                static int irun;
                Slic3r::png::write_gray_to_file_scaled(debug_out_path("support-rasterizer-%d.png", irun++), m_grid_size.x(), m_grid_size.y(), m_grid2.data(), 4);
            }
    #endif // SLIC3R_DEBUG

    #else // SUPPORT_USE_AGG_RASTERIZER
            // Create an EdgeGrid, initialize it with projection, initialize signed distance field.
            m_grid.set_bbox(bbox);
            m_grid.create(*m_support_polygons, grid_resolution);
    #if 0
            if (m_grid.has_intersecting_edges()) {
                // EdgeGrid fails to produce valid signed distance function for self-intersecting polygons.
                m_support_polygons_rotated = simplify_polygons(*m_support_polygons);
                m_support_polygons = &m_support_polygons_rotated;
                m_grid.set_bbox(bbox);
                m_grid.create(*m_support_polygons, grid_resolution);
    //            assert(! m_grid.has_intersecting_edges());
                printf("SupportGridPattern: fixing polygons with intersection %s\n",
                    m_grid.has_intersecting_edges() ? "FAILED" : "SUCCEEDED");
            }
    #endif
            m_grid.calculate_sdf();
    #endif // SUPPORT_USE_AGG_RASTERIZER
            break;
        }

        case smsSnug:
        default:
            // nothing to prepare
            break;
        }
    }

    // Extract polygons from the grid, offsetted by offset_in_grid,
    // and trim the extracted polygons by trimming_polygons.
    // Trimming by the trimming_polygons may split the extracted polygons into pieces.
    // Remove all the pieces, which do not contain any of the island_samples.
    Polygons extract_support(const coord_t offset_in_grid, bool fill_holes
#ifdef SLIC3R_DEBUG
        , const char *step_name, int iRun, size_t layer_id, double print_z
#endif
        )
    {
        switch (m_style) {
        case smsTreeSlim:
        case smsTreeStrong:
        case smsTreeHybrid:
        case smsTreeOrganic:
            assert(false);
            //[[fallthrough]];
            return Polygons();
        case smsGrid:
        {
    #ifdef SUPPORT_USE_AGG_RASTERIZER
            Polygons support_polygons_simplified = contours_simplified(m_grid_size, m_pixel_size, m_bbox.min, m_grid2, offset_in_grid, fill_holes);
    #else // SUPPORT_USE_AGG_RASTERIZER
            // Generate islands, so each island may be tested for overlap with island_samples.
            assert(std::abs(2 * offset_in_grid) < m_grid.resolution());
            Polygons support_polygons_simplified = m_grid.contours_simplified(offset_in_grid, fill_holes);
    #endif // SUPPORT_USE_AGG_RASTERIZER

            ExPolygons islands = diff_ex(support_polygons_simplified, *m_trimming_polygons);

            // Extract polygons, which contain some of the island_samples.
            Polygons out;

            // Sample a single point per input support polygon, keep it as a reference to maintain corresponding
            // polygons if ever these polygons get split into parts by the trimming polygons.
            // As offset_in_grid may be negative, m_support_polygons may stick slightly outside of islands.
            // Trim ti with islands.
            Points samples = island_samples(
                offset_in_grid > 0 ? 
                    // Expanding, thus m_support_polygons are all inside islands.
                    union_ex(*m_support_polygons) :
                    // Shrinking, thus m_support_polygons may be trimmed a tiny bit by islands.
                    intersection_ex(*m_support_polygons, islands));

            std::vector<std::pair<Point,bool>> samples_inside;
            for (ExPolygon &island : islands) {
                BoundingBox bbox = get_extents(island.contour);
                // Samples are sorted lexicographically.
                auto it_lower = std::lower_bound(samples.begin(), samples.end(), Point(bbox.min - Point(1, 1)));
                auto it_upper = std::upper_bound(samples.begin(), samples.end(), Point(bbox.max + Point(1, 1)));
                samples_inside.clear();
                for (auto it = it_lower; it != it_upper; ++ it)
                    if (bbox.contains(*it))
                        samples_inside.push_back(std::make_pair(*it, false));
                if (! samples_inside.empty()) {
                    // For all samples_inside count the boundary crossing.
                    for (size_t i_contour = 0; i_contour <= island.holes.size(); ++ i_contour) {
                        Polygon &contour = (i_contour == 0) ? island.contour : island.holes[i_contour - 1];
                        Points::const_iterator i = contour.points.begin();
                        Points::const_iterator j = contour.points.end() - 1;
                        for (; i != contour.points.end(); j = i ++) {
                            //FIXME this test is not numerically robust. Particularly, it does not handle horizontal segments at y == point(1) well.
                            // Does the ray with y == point(1) intersect this line segment?
                            for (auto &sample_inside : samples_inside) {
                                if (((*i)(1) > sample_inside.first(1)) != ((*j)(1) > sample_inside.first(1))) {
                                    double x1 = (double)sample_inside.first(0);
                                    double x2 = (double)(*i)(0) + (double)((*j)(0) - (*i)(0)) * (double)(sample_inside.first(1) - (*i)(1)) / (double)((*j)(1) - (*i)(1));
                                    if (x1 < x2)
                                        sample_inside.second = !sample_inside.second;
                                }
                            }
                        }
                    }
                    // If any of the sample is inside this island, add this island to the output.
                    for (auto &sample_inside : samples_inside)
                        if (sample_inside.second) {
                            polygons_append(out, std::move(island));
                            island.clear();
                            break;
                        }
                }
            }

    #ifdef SLIC3R_DEBUG
            BoundingBox bbox = get_extents(*m_trimming_polygons);
            if (! islands.empty())
                bbox.merge(get_extents(islands));
            if (!out.empty())
                bbox.merge(get_extents(out));
            if (!support_polygons_simplified.empty())
                bbox.merge(get_extents(support_polygons_simplified));
            SVG svg(debug_out_path("extract_support_from_grid_trimmed-%s-%d-%d-%lf.svg", step_name, iRun, layer_id, print_z).c_str(), bbox);
            if (svg.is_opened()) {
                svg.draw(union_ex(support_polygons_simplified), "gray", 0.25f);
                svg.draw(islands, "red", 0.5f);
                svg.draw(union_ex(out), "green", 0.5f);
                svg.draw(union_ex(*m_support_polygons), "blue", 0.5f);
                svg.draw_outline(islands, "red", "red", scale_(0.05));
                svg.draw_outline(union_ex(out), "green", "green", scale_(0.05));
                svg.draw_outline(union_ex(*m_support_polygons), "blue", "blue", scale_(0.05));
                for (const Point& pt : samples)
                    svg.draw(pt, "black", coord_t(scale_(0.15)));
                svg.Close();
            }
    #endif /* SLIC3R_DEBUG */

            if (m_support_angle != 0.)
                polygons_rotate(out, m_support_angle);
            return out;
        }
        case smsSnug:
            // Merge the support polygons by applying morphological closing and inwards smoothing.
            auto closing_distance   = scaled<float>(m_support_material_closing_radius);
            auto smoothing_distance = scaled<float>(m_extrusion_width);
#ifdef SLIC3R_DEBUG
            SVG::export_expolygons(debug_out_path("extract_support_from_grid_trimmed-%s-%d-%d-%lf.svg", step_name, iRun, layer_id, print_z),
                { { { diff_ex(expand(*m_support_polygons, closing_distance), closing(*m_support_polygons, closing_distance, SUPPORT_SURFACES_OFFSET_PARAMETERS)) }, { "closed", "blue",   0.5f } },
                  { { union_ex(smooth_outward(closing(*m_support_polygons, closing_distance, SUPPORT_SURFACES_OFFSET_PARAMETERS), smoothing_distance)) },           { "regularized", "red", "black", "", scaled<coord_t>(0.1f), 0.5f } },
                  { { union_ex(*m_support_polygons) },                                                                                                              { "src",   "green",  0.5f } },
                });
#endif /* SLIC3R_DEBUG */
            //FIXME do we want to trim with the object here? On one side the columns will be thinner, on the other side support interfaces may disappear for snug supports.
            // return diff(smooth_outward(closing(*m_support_polygons, closing_distance, SUPPORT_SURFACES_OFFSET_PARAMETERS), smoothing_distance), *m_trimming_polygons);
            return smooth_outward(closing(*m_support_polygons, closing_distance, SUPPORT_SURFACES_OFFSET_PARAMETERS), smoothing_distance);
        }
        assert(false);
        return Polygons();
    }

#if defined(SLIC3R_DEBUG) && ! defined(SUPPORT_USE_AGG_RASTERIZER)
    void serialize(const std::string &path)
    {
        FILE *file = ::fopen(path.c_str(), "wb");
        ::fwrite(&m_support_spacing, 8, 1, file);
        ::fwrite(&m_support_angle, 8, 1, file);
        uint32_t n_polygons = m_support_polygons->size();
        ::fwrite(&n_polygons, 4, 1, file);
        for (uint32_t i = 0; i < n_polygons; ++ i) {
            const Polygon &poly = (*m_support_polygons)[i];
            uint32_t n_points = poly.size();
            ::fwrite(&n_points, 4, 1, file);
            for (uint32_t j = 0; j < n_points; ++ j) {
                const Point &pt = poly.points[j];
                ::fwrite(&pt.x(), sizeof(coord_t), 1, file);
                ::fwrite(&pt.y(), sizeof(coord_t), 1, file);
            }
        }
        n_polygons = m_trimming_polygons->size();
        ::fwrite(&n_polygons, 4, 1, file);
        for (uint32_t i = 0; i < n_polygons; ++ i) {
            const Polygon &poly = (*m_trimming_polygons)[i];
            uint32_t n_points = poly.size();
            ::fwrite(&n_points, 4, 1, file);
            for (uint32_t j = 0; j < n_points; ++ j) {
                const Point &pt = poly.points[j];
                ::fwrite(&pt.x(), sizeof(coord_t), 1, file);
                ::fwrite(&pt.y(), sizeof(coord_t), 1, file);
            }
        }
        ::fclose(file);
    }

    static SupportGridPattern deserialize(const std::string &path, int which = -1)
    {
        SupportGridPattern out;
        out.deserialize_(path, which);
        return out;
    }

    // Deserialization constructor
    bool deserialize_(const std::string &path, int which = -1)
    {
        FILE *file = ::fopen(path.c_str(), "rb");
        if (file == nullptr)
            return false;

        m_support_polygons = &m_support_polygons_deserialized;
        m_trimming_polygons = &m_trimming_polygons_deserialized;

        ::fread(&m_support_spacing, 8, 1, file);
        ::fread(&m_support_angle, 8, 1, file);
        //FIXME
        //m_support_spacing *= 0.01 / 2;
        uint32_t n_polygons;
        ::fread(&n_polygons, 4, 1, file);
        m_support_polygons_deserialized.reserve(n_polygons);
        int32_t scale = 1;
        for (uint32_t i = 0; i < n_polygons; ++ i) {
            Polygon poly;
            uint32_t n_points;
            ::fread(&n_points, 4, 1, file);
            poly.points.reserve(n_points);
            for (uint32_t j = 0; j < n_points; ++ j) {
                coord_t x, y;
                ::fread(&x, sizeof(coord_t), 1, file);
                ::fread(&y, sizeof(coord_t), 1, file);
                poly.points.emplace_back(Point(x * scale, y * scale));
            }
            printf("Polygon %d, area: %lf\n", i, area(poly.points));
            if (which == -1 || which == i)
                m_support_polygons_deserialized.emplace_back(std::move(poly));
        }
        ::fread(&n_polygons, 4, 1, file);
        m_trimming_polygons_deserialized.reserve(n_polygons);
        for (uint32_t i = 0; i < n_polygons; ++ i) {
            Polygon poly;
            uint32_t n_points;
            ::fread(&n_points, 4, 1, file);
            poly.points.reserve(n_points);
            for (uint32_t j = 0; j < n_points; ++ j) {
                coord_t x, y;
                ::fread(&x, sizeof(coord_t), 1, file);
                ::fread(&y, sizeof(coord_t), 1, file);
                poly.points.emplace_back(Point(x * scale, y * scale));
            }
            m_trimming_polygons_deserialized.emplace_back(std::move(poly));
        }
        ::fclose(file);

        m_support_polygons_deserialized = simplify_polygons(m_support_polygons_deserialized);
        //m_support_polygons_deserialized = to_polygons(union_ex(m_support_polygons_deserialized, false));

        // Create an EdgeGrid, initialize it with projection, initialize signed distance field.
        coord_t grid_resolution = coord_t(scale_(m_support_spacing));
        BoundingBox bbox = get_extents(*m_support_polygons);
        bbox.offset(20);
        bbox.align_to_grid(grid_resolution);
        m_grid.set_bbox(bbox);
        m_grid.create(*m_support_polygons, grid_resolution);
        m_grid.calculate_sdf();
        return true;
    }

    const Polygons& support_polygons() const { return *m_support_polygons; }
    const Polygons& trimming_polygons() const { return *m_trimming_polygons; }
    const EdgeGrid::Grid& grid() const { return m_grid; }

#endif // defined(SLIC3R_DEBUG) && ! defined(SUPPORT_USE_AGG_RASTERIZER)

private:
    SupportGridPattern() {}
    SupportGridPattern& operator=(const SupportGridPattern &rhs);

#ifdef SUPPORT_USE_AGG_RASTERIZER
    // Dilate the trimming region (unmask the boundary pixels).
    static std::vector<unsigned char> dilate_trimming_region(const std::vector<unsigned char> &trimming, const Vec2i32 &grid_size)
    {
        std::vector<unsigned char> dilated(trimming.size(), 0);
        for (int r = 1; r + 1 < grid_size.y(); ++ r)
            for (int c = 1; c + 1 < grid_size.x(); ++ c) {
                //int addr = c + r * m_grid_size.x();
                // 4-neighborhood is not sufficient.
                // dilated[addr] = trimming[addr] != 0 && trimming[addr - 1] != 0 && trimming[addr + 1] != 0 && trimming[addr - m_grid_size.x()] != 0 && trimming[addr + m_grid_size.x()] != 0;
                // 8-neighborhood
                int addr = c + (r - 1) * grid_size.x();
                bool b = trimming[addr - 1] != 0 && trimming[addr] != 0 && trimming[addr + 1] != 0;
                addr += grid_size.x();
                b = b && trimming[addr - 1] != 0 && trimming[addr] != 0 && trimming[addr + 1] != 0;
                addr += grid_size.x();
                b = b && trimming[addr - 1] != 0 && trimming[addr] != 0 && trimming[addr + 1] != 0;
                dilated[addr - grid_size.x()] = b;
            }
        return dilated;
    }

    // Seed fill each of the (oversampling x oversampling) block up to the dilated trimming region.
    static void seed_fill_block(std::vector<unsigned char> &grid, Vec2i32 grid_size, const std::vector<unsigned char> &trimming,const Vec2i32 &grid_blocks, int oversampling)
    {
        int size      = oversampling;
        int stride    = grid_size.x();
        for (int block_r = 0; block_r < grid_blocks.y(); ++ block_r)
            for (int block_c = 0; block_c < grid_blocks.x(); ++ block_c) {
                // Propagate the support pixels over the macro cell up to the trimming mask.
                int                  addr      = block_c * size + 1 + (block_r * size + 1) * stride;
                unsigned char       *grid_data = grid.data() + addr;
                const unsigned char *mask_data = trimming.data() + addr;
                // Top to bottom propagation.
                #define PROPAGATION_STEP(offset) \
                    do { \
                        int addr = r * stride + c; \
                        int addr2 = addr + offset; \
                        if (grid_data[addr2] && ! mask_data[addr] && ! mask_data[addr2]) \
                            grid_data[addr] = 1; \
                    } while (0);
                for (int r = 0; r < size; ++ r) {
                    if (r > 0)
                        for (int c = 0; c < size; ++ c)
                            PROPAGATION_STEP(- stride);
                    for (int c = 1; c < size; ++ c)
                        PROPAGATION_STEP(- 1);
                    for (int c = size - 2; c >= 0; -- c)
                        PROPAGATION_STEP(+ 1);
                }
                // Bottom to top propagation.
                for (int r = size - 2; r >= 0; -- r) {
                    for (int c = 0; c < size; ++ c)
                        PROPAGATION_STEP(+ stride);
                    for (int c = 1; c < size; ++ c)
                        PROPAGATION_STEP(- 1);
                    for (int c = size - 2; c >= 0; -- c)
                        PROPAGATION_STEP(+ 1);
                }
                #undef PROPAGATION_STEP
            }
    }
#endif // SUPPORT_USE_AGG_RASTERIZER

#if 0
    // Get some internal point of an expolygon, to be used as a representative
    // sample to test, whether this island is inside another island.
    //FIXME this was quick, but not sufficiently robust.
    static Point island_sample(const ExPolygon &expoly)
    {
        // Find the lowest point lexicographically.
        const Point *pt_min = &expoly.contour.points.front();
        for (size_t i = 1; i < expoly.contour.points.size(); ++ i)
            if (expoly.contour.points[i] < *pt_min)
                pt_min = &expoly.contour.points[i];

        // Lowest corner will always be convex, in worst case denegenerate with zero angle.
        const Point &p1 = (pt_min == &expoly.contour.points.front()) ? expoly.contour.points.back() : *(pt_min - 1);
        const Point &p2 = *pt_min;
        const Point &p3 = (pt_min == &expoly.contour.points.back()) ? expoly.contour.points.front() : *(pt_min + 1);

        Vector v  = (p3 - p2) + (p1 - p2);
        double l2 = double(v(0))*double(v(0))+double(v(1))*double(v(1));
        if (l2 == 0.)
            return p2;
        double coef = 20. / sqrt(l2);
        return Point(p2(0) + coef * v(0), p2(1) + coef * v(1));
    }
#endif

    // Sample one internal point per expolygon.
    // FIXME this is quite an overkill to calculate a complete offset just to get a single point, but at least it is robust.
    static Points island_samples(const ExPolygons &expolygons)
    {
        Points pts;
        pts.reserve(expolygons.size());
        for (const ExPolygon &expoly : expolygons)
            if (expoly.contour.points.size() > 2) {
                #if 0
                    pts.push_back(island_sample(expoly));
                #else 
                    Polygons polygons = offset(expoly, - 20.f);
                    for (const Polygon &poly : polygons)
                        if (! poly.points.empty()) {
                            // Take a small fixed number of samples of this polygon for robustness.
                            int num_points  = int(poly.points.size());
                            int num_samples = std::min(num_points, 4);
                            int stride = num_points / num_samples;
                            for (int i = 0; i < num_points; i += stride)
                                pts.push_back(poly.points[i]);
                            break;
                        }
                #endif
            }
        // Sort the points lexicographically, so a binary search could be used to locate points inside a bounding box.
        std::sort(pts.begin(), pts.end());
        return pts;
    } 

    SupportMaterialStyle    m_style;
    const Polygons         *m_support_polygons;
    const Polygons         *m_trimming_polygons;
    Polygons                m_support_polygons_rotated;
    Polygons                m_trimming_polygons_rotated;
    // Angle in radians, by which the whole support is rotated.
    coordf_t                m_support_angle;
    // X spacing of the support lines parallel with the Y axis.
    coordf_t                m_support_spacing;
    coordf_t                m_extrusion_width;
    // For snug supports: Morphological closing of support areas.
    coordf_t                m_support_material_closing_radius;

#ifdef SUPPORT_USE_AGG_RASTERIZER
    Vec2i32                       m_grid_size;
    double                      m_pixel_size;
    BoundingBox                 m_bbox;
    std::vector<unsigned char>  m_grid2;
#else // SUPPORT_USE_AGG_RASTERIZER
    Slic3r::EdgeGrid::Grid      m_grid;
#endif // SUPPORT_USE_AGG_RASTERIZER

#ifdef SLIC3R_DEBUG
    // support for deserialization of m_support_polygons, m_trimming_polygons
    Polygons                m_support_polygons_deserialized;
    Polygons                m_trimming_polygons_deserialized;
#endif /* SLIC3R_DEBUG */
};

namespace SupportMaterialInternal {
    static inline bool has_bridging_perimeters(const ExtrusionLoop &loop)
    {
        for (const ExtrusionPath &ep : loop.paths)
            if (ep.role() == erOverhangPerimeter && ! ep.polyline.empty())
                return int(ep.size()) >= (ep.is_closed() ? 3 : 2);
        return false;
    }
    static bool has_bridging_perimeters(const ExtrusionEntityCollection &perimeters)
    {
        for (const ExtrusionEntity *ee : perimeters.entities) {
            if (ee->is_collection()) {
                for (const ExtrusionEntity *ee2 : static_cast<const ExtrusionEntityCollection*>(ee)->entities) {
                    assert(! ee2->is_collection());
                    if (ee2->is_loop())
                        if (has_bridging_perimeters(*static_cast<const ExtrusionLoop*>(ee2)))
                            return true;
                }
            } else if (ee->is_loop() && has_bridging_perimeters(*static_cast<const ExtrusionLoop*>(ee)))
                return true;
        }
        return false;
    }
    static bool has_bridging_fills(const ExtrusionEntityCollection &fills)
    {
        for (const ExtrusionEntity *ee : fills.entities) {
            assert(ee->is_collection());
            for (const ExtrusionEntity *ee2 : static_cast<const ExtrusionEntityCollection*>(ee)->entities) {
                assert(! ee2->is_collection());
                assert(! ee2->is_loop());
                if (ee2->role() == erBridgeInfill || ee2->role() == erInternalBridgeInfill)
                    return true;
            }
        }
        return false;
    }
    static bool has_bridging_extrusions(const Layer &layer) 
    {
        for (const LayerRegion *region : layer.regions()) {
            if (SupportMaterialInternal::has_bridging_perimeters(region->perimeters))
                return true;
            if (region->fill_surfaces.has(stBottomBridge) && has_bridging_fills(region->fills))
                return true;
        }
        return false;
    }

    static inline void collect_bridging_perimeter_areas(const ExtrusionLoop &loop, const float expansion_scaled, Polygons &out)
    {
        assert(expansion_scaled >= 0.f);
        for (const ExtrusionPath &ep : loop.paths)
            if (ep.role() == erOverhangPerimeter && ! ep.polyline.empty()) {
                float exp = 0.5f * (float)scale_(ep.width) + expansion_scaled;
                if (ep.is_closed()) {
                    if (ep.size() >= 3) {
                        // This is a complete loop.
                        // Add the outer contour first.
                        Polygon poly;
                        // Convert Points3 to Points
                        for (const Point3 &p3 : ep.polyline.points)
                            poly.points.emplace_back(p3.x(), p3.y());
                        poly.points.pop_back();
                        if (poly.area() < 0)
                            poly.reverse();
                        polygons_append(out, offset(poly, exp, SUPPORT_SURFACES_OFFSET_PARAMETERS));
                        Polygons holes = offset(poly, - exp, SUPPORT_SURFACES_OFFSET_PARAMETERS);
                        polygons_reverse(holes);
                        polygons_append(out, holes);
                    }
                } else if (ep.size() >= 2) {
                    // Offset the polyline.
                    polygons_append(out, offset(ep.polyline, exp, SUPPORT_SURFACES_OFFSET_PARAMETERS));
                }
            }
    }
    static void collect_bridging_perimeter_areas(const ExtrusionEntityCollection &perimeters, const float expansion_scaled, Polygons &out)
    {
        for (const ExtrusionEntity *ee : perimeters.entities) {
            if (ee->is_collection()) {
                for (const ExtrusionEntity *ee2 : static_cast<const ExtrusionEntityCollection*>(ee)->entities) {
                    assert(! ee2->is_collection());
                    if (ee2->is_loop())
                        collect_bridging_perimeter_areas(*static_cast<const ExtrusionLoop*>(ee2), expansion_scaled, out);
                }
            } else if (ee->is_loop())
                collect_bridging_perimeter_areas(*static_cast<const ExtrusionLoop*>(ee), expansion_scaled, out);
        }
    }

    static void remove_bridges_from_contacts(
        const PrintConfig   &print_config, 
        const Layer         &lower_layer,
        const Polygons      &lower_layer_polygons,
        const LayerRegion   &layerm,
        float                fw, 
        Polygons            &contact_polygons)
    {
        // compute the area of bridging perimeters
        Polygons bridges;
        {
            // Surface supporting this layer, expanded by 0.5 * nozzle_diameter, as we consider this kind of overhang to be sufficiently supported.
            Polygons lower_grown_slices = expand(lower_layer_polygons,
                //FIXME to mimic the decision in the perimeter generator, we should use half the external perimeter width.
                0.5f * float(scale_(print_config.nozzle_diameter.get_at(layerm.region().config().outer_wall_filament_id-1))),
                SUPPORT_SURFACES_OFFSET_PARAMETERS);
            // Collect perimeters of this layer.
            //FIXME split_at_first_point() could split a bridge mid-way
        #if 0
            Polylines overhang_perimeters = layerm.perimeters.as_polylines();
            // workaround for Clipper bug, see Slic3r::Polygon::clip_as_polyline()
            for (Polyline &polyline : overhang_perimeters)
                polyline.points[0].x += 1;
            // Trim the perimeters of this layer by the lower layer to get the unsupported pieces of perimeters.
            overhang_perimeters = diff_pl(overhang_perimeters, lower_grown_slices);
        #else
            Polylines overhang_perimeters = diff_pl(layerm.perimeters.as_polylines(), lower_grown_slices);
        #endif
            
            // only consider straight overhangs
            // only consider overhangs having endpoints inside layer's slices
            // convert bridging polylines into polygons by inflating them with their thickness
            // since we're dealing with bridges, we can't assume width is larger than spacing,
            // so we take the largest value and also apply safety offset to be ensure no gaps
            // are left in between
            // BBS
            const PrintObjectConfig& object_config = layerm.layer()->object()->config();
            Flow perimeter_bridge_flow = layerm.bridging_flow(frPerimeter, object_config.thick_bridges);
            //FIXME one may want to use a maximum of bridging flow width and normal flow width, as the perimeters are calculated using the normal flow
            // and then turned to bridging flow, thus their centerlines are derived from non-bridging flow and expanding them by a bridging flow
            // may not expand them to the edge of their respective islands.
            const float w = float(0.5 * std::max(perimeter_bridge_flow.scaled_width(), perimeter_bridge_flow.scaled_spacing())) + scaled<float>(0.001);
            for (Polyline &polyline : overhang_perimeters)
                if (polyline.is_straight()) {
                    // This is a bridge 
                    polyline.extend_start(fw);
                    polyline.extend_end(fw);
                    // Is the straight perimeter segment supported at both sides?
                    Point pts[2]       = { polyline.first_point(), polyline.last_point() };
                    bool  supported[2] = { false, false };
                    for (size_t i = 0; i < lower_layer.lslices.size() && ! (supported[0] && supported[1]); ++ i)
                        for (int j = 0; j < 2; ++ j)
                            if (! supported[j] && lower_layer.lslices_bboxes[i].contains(pts[j]) && lower_layer.lslices[i].contains(pts[j]))
                                supported[j] = true;
                    if (supported[0] && supported[1])
                        // Offset a polyline into a thick line.
                        polygons_append(bridges, offset(polyline, w));
                }
            bridges = union_(bridges);
        }
        // remove the entire bridges and only support the unsupported edges
        //FIXME the brided regions are already collected as layerm.bridged. Use it?
        for (const Surface &surface : layerm.fill_surfaces.surfaces)
            if (surface.surface_type == stBottomBridge && surface.bridge_angle >= 0.0)
                polygons_append(bridges, surface.expolygon);
        //FIXME add the gap filled areas. Extrude the gaps with a bridge flow?
        // Remove the unsupported ends of the bridges from the bridged areas.
        //FIXME add supports at regular intervals to support long bridges!
        bridges = diff(bridges,
                // Offset unsupported edges into polygons.
                offset(layerm.unsupported_bridge_edges, scale_(SUPPORT_MATERIAL_MARGIN), SUPPORT_SURFACES_OFFSET_PARAMETERS));
        // Remove bridged areas from the supported areas.
        contact_polygons = diff(contact_polygons, bridges, ApplySafetyOffset::Yes);

        #ifdef SLIC3R_DEBUG
            static int iRun = 0;
            SVG::export_expolygons(debug_out_path("support-top-contacts-remove-bridges-run%d.svg", iRun ++),
                { { { union_ex(offset(layerm.unsupported_bridge_edges, scale_(SUPPORT_MATERIAL_MARGIN), SUPPORT_SURFACES_OFFSET_PARAMETERS)) }, { "unsupported_bridge_edges", "orange", 0.5f } },
                  { { union_ex(contact_polygons) },            { "contact_polygons",           "blue",   0.5f } },
                  { { union_ex(bridges) },                     { "bridges",                    "red",    "black", "", scaled<coord_t>(0.1f), 0.5f } } });
        #endif /* SLIC3R_DEBUG */
    }
}

std::vector<Polygons> PrintObjectSupportMaterial::buildplate_covered(const PrintObject &object) const
{
    // Build support on a build plate only? If so, then collect and union all the surfaces below the current layer.
    // Unfortunately this is an inherently serial process.
    const bool            buildplate_only = this->build_plate_only();
    std::vector<Polygons> buildplate_covered;
    if (buildplate_only) {
        BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::buildplate_covered() - start";
        buildplate_covered.assign(object.layers().size(), Polygons());
        //FIXME prefix sum algorithm, parallelize it! Parallelization will also likely be more numerically stable.
        for (size_t layer_id = 1; layer_id < object.layers().size(); ++ layer_id) {
            const Layer &lower_layer = *object.layers()[layer_id-1];
            // Merge the new slices with the preceding slices.
            // Apply the safety offset to the newly added polygons, so they will connect
            // with the polygons collected before,
            // but don't apply the safety offset during the union operation as it would
            // inflate the polygons over and over.
            Polygons &covered = buildplate_covered[layer_id];
            covered = buildplate_covered[layer_id - 1];
            polygons_append(covered, offset(lower_layer.lslices, scale_(0.01)));
            covered = union_(covered);
        }
        BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::buildplate_covered() - end";
    }
    return buildplate_covered;
}

struct SupportAnnotations
{
    SupportAnnotations(const PrintObject &object, const std::vector<Polygons> &buildplate_covered) :
        enforcers_layers(object.slice_support_enforcers()),
        blockers_layers(object.slice_support_blockers()),
        buildplate_covered(buildplate_covered)
    {
        // Append custom supports.
        object.project_and_append_custom_facets(false, EnforcerBlockerType::ENFORCER, enforcers_layers);
        object.project_and_append_custom_facets(false, EnforcerBlockerType::BLOCKER, blockers_layers);

        // Expand the blocker a bit. Custom blockers produce strips
        // spanning just the projection between the two slices.
        // Subtracting them as they are may leave unwanted narrow
        // residues of diff_polygons that would then be supported.
        for (auto& blocker : blockers_layers) {
            if (!blocker.empty())
                blocker = expand(union_(blocker), float(1000. * SCALED_EPSILON));
        }
    }

    std::vector<Polygons>         enforcers_layers;
    std::vector<Polygons>         blockers_layers;
    // Orca patch: support_blocked_zones(), filled by top_contact_layers(). Empty when nothing is painted.
    std::vector<Polygons>         blocked_zones;
    const std::vector<Polygons>&  buildplate_covered;
};

struct SlicesMarginCache
{
    float       offset { -1 };
    // Trimming polygons, including possibly the "build plate only" mask.
    Polygons    polygons;
    // Trimming polygons, without the "build plate only" mask. If empty, use polygons.
    Polygons    all_polygons;
};

// BBS
static const double length_thresh_well_supported = scale_(6);  // min: 6mm
static const double area_thresh_well_supported = SQ(length_thresh_well_supported);  // min: 6x6=36mm^2
static const double sharp_tail_xy_gap = 0.2f;
static const double no_overlap_xy_gap = 0.2f;
static const double sharp_tail_max_support_height = 16.f;

// Tuple: overhang_polygons, contact_polygons, enforcer_polygons, no_interface_offset
// no_interface_offset: minimum of external perimeter widths
static inline ExPolygons detect_overhangs(
    const Layer             &layer,
    const size_t             layer_id,
    Polygons                &lower_layer_polygons,
    const PrintConfig       &print_config, 
    const PrintObjectConfig &object_config,
    SupportAnnotations      &annotations, 
    const double             gap_xy
#ifdef SLIC3R_DEBUG
    , size_t                 iRun
#endif // SLIC3R_DEBUG
    )
{
    // Snug overhang polygons.
    Polygons overhang_polygons;

    // BBS.
    const bool   auto_normal_support = object_config.support_type.value == stNormalAuto;
    const bool   buildplate_only = ! annotations.buildplate_covered.empty();
    // If user specified a custom angle threshold, convert it to radians.
    // Zero means automatic overhang detection.
    // +1 makes the threshold inclusive
    double thresh_angle = object_config.support_threshold_angle.value > 0 ? object_config.support_threshold_angle.value + 1 : 0;
    thresh_angle = std::min(thresh_angle, 89.); // BBS should be smaller than 90
    const double threshold_rad = Geometry::deg2rad(thresh_angle);
    const bool bridge_no_support = object_config.bridge_no_support.value;
    // Orca patch: Normal support expansion (support_expansion) is no longer added here, see top_contact_layers().
    // Build plate tilt: compute per-layer XY shift for tilted gravity direction
    const Vec2d  tilt_slope = build_plate_tilt_slope(print_config);
    const bool   has_tilt   = tilt_slope.cwiseAbs().maxCoeff() > EPSILON;
    float lower_layer_offset = 0;

    if (layer_id == 0)
    {
        // Don't fill in the holes. The user may apply a higher raft_expansion if one wants a better 1st layer adhesion.
        overhang_polygons = to_polygons(layer.lslices);

        for (auto& slice : layer.lslices) {
            auto bbox_size = get_extents(slice).size();
            if (g_config_support_sharp_tails &&
                !(bbox_size.x() > length_thresh_well_supported && bbox_size.y() > length_thresh_well_supported))
            {
                layer.sharp_tails.push_back(slice);
                layer.sharp_tails_height.push_back(layer.height);
            }
        }
    }
    else if (! layer.regions().empty())
    {
        // Generate overhang / contact_polygons for non-raft layers.
        const Layer &lower_layer  = *layer.lower_layer;
        const bool   has_enforcer = !annotations.enforcers_layers.empty() && !annotations.enforcers_layers[layer_id].empty();
        // Can't directly use lower_layer.lslices, or we'll miss some very sharp tails.
        // Filter out areas whose diameter that is smaller than extrusion_width. Do not use offset2() for this purpose!
        // FIXME if there are multiple regions with different extrusion width, the following code may not be right.
        float fw = float(layer.regions().front()->flow(frExternalPerimeter).scaled_width());
        ExPolygons lower_layer_expolys;
        for (const ExPolygon& expoly : lower_layer.lslices) {
            if (!offset_ex(expoly, -fw / 2).empty()) {
                lower_layer_expolys.emplace_back(expoly);
            }
        }

        // Apply build plate tilt: shift lower layer polygons to simulate tilted gravity.
        // This is loop-invariant across regions, so compute it once here.
        const Polygons *effective_lower = &lower_layer_polygons;
        Polygons tilted_lower;
        if (has_tilt) {
            tilted_lower = lower_layer_polygons;
            translate(tilted_lower, Point::new_scale(tilt_slope * lower_layer.height));
            effective_lower = &tilted_lower;
        }

        for (LayerRegion *layerm : layer.regions()) {
            // Extrusion width accounts for the roundings of the extrudates.
            // It is the maximum widh of the extrudate.
            float fw = float(layerm->flow(frExternalPerimeter).scaled_width());
            lower_layer_offset  = 
                (layer_id < (size_t)object_config.enforce_support_layers.value) ? 
                    // Enforce a full possible support, ignore the overhang angle.
                    0.f :
                (threshold_rad > 0. ? 
                    // Overhang defined by an angle.
                    float(scale_(lower_layer.height / tan(threshold_rad))) :
                    // Overhang defined by overlap.
                    fw - float(scale_(object_config.support_threshold_overlap.get_abs_value(unscale_(fw)))));
            // Overhang polygons for this layer and region.
            Polygons diff_polygons;
            Polygons layerm_polygons = to_polygons(layerm->slices.surfaces);
            if (lower_layer_offset == 0.f) {
                // Support everything.
                diff_polygons = diff(layerm_polygons, *effective_lower);
                if (buildplate_only) {
                    // Don't support overhangs above the top surfaces.
                    // This step is done before the contact surface is calculated by growing the overhang region.
                    diff_polygons = diff(diff_polygons, annotations.buildplate_covered[layer_id]);
                }
            } else if (auto_normal_support) {
                // Get the regions needing a suport, collapse very tiny spots.
                //FIXME cache the lower layer offset if this layer has multiple regions.
                diff_polygons =
                    diff(layerm_polygons,
                            expand(*effective_lower, lower_layer_offset, SUPPORT_SURFACES_OFFSET_PARAMETERS));
                if (buildplate_only && ! annotations.buildplate_covered[layer_id].empty()) {
                    // Don't support overhangs above the top surfaces.
                    // This step is done before the contact surface is calculated by growing the overhang region.
                    diff_polygons = diff(diff_polygons, annotations.buildplate_covered[layer_id]);
                }
                if (! diff_polygons.empty()) {
                    // Offset the support regions back to a full overhang, restrict them to the full overhang.
                    // This is done to increase size of the supporting columns below, as they are calculated by
                    // propagating these contact surfaces downwards.
                    diff_polygons = diff(intersection(expand(diff_polygons, lower_layer_offset, SUPPORT_SURFACES_OFFSET_PARAMETERS), layerm_polygons), *effective_lower);
                }
                //FIXME add user defined filtering here based on minimal area or minimum radius or whatever.

                // BBS
                if (g_config_support_sharp_tails) {
                    for (ExPolygon& expoly : layerm->raw_slices) {
                        if (offset_ex(expoly, -0.5 * fw).empty()) continue;
                        bool is_sharp_tail = false;
                        float accum_height = layer.height;

                        // 1. nothing below
                        // Check whether this is a sharp tail region.
                        // Should use lower_layer_expolys without any offset. Otherwise, it may missing sharp tails near the main body.
                        if (!overlaps(offset_ex(expoly, 0.5 * fw), lower_layer_expolys)) {
                            is_sharp_tail = expoly.area() < area_thresh_well_supported && !offset_ex(expoly, -0.1 * fw).empty();
                        }

                        if (is_sharp_tail) {
                            ExPolygons overhang = diff_ex({ expoly }, lower_layer_expolys);
                            layer.sharp_tails.push_back(expoly);
                            layer.sharp_tails_height.push_back(accum_height);
                            overhang = offset_ex(overhang, 0.05 * fw);
                            polygons_append(diff_polygons, to_polygons(overhang));
                        }
                    }
                }
            }

            if (diff_polygons.empty())
                continue;

            // Apply the "support blockers".
            if (!annotations.blockers_layers.empty() && !annotations.blockers_layers[layer_id].empty()) {
                const auto& blocker = annotations.blockers_layers[layer_id];
                diff_polygons = diff(diff_polygons, blocker);
                layer.sharp_tails = diff_ex(layer.sharp_tails, blocker);
            }
            // Orca patch: an overhang inside the zone of a painted support blocker gets no support either
            // (support_blocked_zones()), and the strip narrower than a perimeter that this leaves beside the zone is
            // no overhang of its own.
            if (!annotations.blocked_zones.empty() && !annotations.blocked_zones[layer_id].empty()) {
                const Polygons& zone = annotations.blocked_zones[layer_id];
                diff_polygons = diff_blocked_zone(diff_polygons, zone, fw, false);
                layer.sharp_tails = diff_ex(layer.sharp_tails, zone);
            }

            if (bridge_no_support) {
                //FIXME Expensive, potentially not precise enough. Misses gap fill extrusions, which bridge.
                SupportMaterialInternal::remove_bridges_from_contacts(
                    print_config, lower_layer, lower_layer_polygons, *layerm, fw, diff_polygons);
            }

            if (diff_polygons.empty() || offset(diff_polygons, -0.1 * fw).empty())
                continue;

            polygons_append(overhang_polygons, diff_polygons);
        } // for each layer.region
    }

    ExPolygons overhang_areas = union_ex(overhang_polygons);
    // check cantilever
    if (layer.lower_layer) {
        for (ExPolygon& poly : overhang_areas) {
            float fw = float(layer.regions().front()->flow(frExternalPerimeter).scaled_width());
            auto cluster_boundary_ex = intersection_ex(poly, offset_ex(layer.lower_layer->lslices, std::max(fw, lower_layer_offset) + scale_(0.1)));
            Polygons cluster_boundary = to_polygons(cluster_boundary_ex);
            if (cluster_boundary.empty()) continue;
            double dist_max = 0;
            for (auto& pt : poly.contour.points) {
                double dist_pt = std::numeric_limits<double>::max();
                for (auto& ply : cluster_boundary) {
                    double d = ply.distance_to(pt);
                    dist_pt = std::min(dist_pt, d);
                }
                dist_max = std::max(dist_max, dist_pt);
            }
            if (dist_max > scale_(3)) {  // is cantilever if the farmost point is larger than 3mm away from base                            
                layer.cantilevers.emplace_back(poly);
            }
        }
    }

    return overhang_areas;
}

// Tuple: overhang_polygons, contact_polygons, enforcer_polygons, no_interface_offset
// no_interface_offset: minimum of external perimeter widths
static inline std::tuple<Polygons, Polygons, double> detect_contacts(
    const Layer& layer,
    const size_t             layer_id,
    Polygons& overhang_polygons,
    Polygons& lower_layer_polygons,
    const PrintConfig& print_config,
    const PrintObjectConfig& object_config,
    SupportAnnotations& annotations,
    SlicesMarginCache& slices_margin,
    const double             gap_xy
#ifdef SLIC3R_DEBUG
    , size_t                 iRun
#endif // SLIC3R_DEBUG
)
{
    // Expanded for stability, trimmed by gap_xy.
    Polygons contact_polygons;
    // Enforcers projected to overhangs, trimmed
    Polygons enforcer_polygons;

    // BBS.
    const bool   auto_normal_support = object_config.support_type.value == stNormalAuto;
    const bool   buildplate_only = !annotations.buildplate_covered.empty();
    float        no_interface_offset = 0.f;

    if (layer_id == 0)
    {
        // Expand for better stability.
        contact_polygons = object_config.raft_expansion.value > 0 ? expand(overhang_polygons, scaled<float>(object_config.raft_expansion.value)) : overhang_polygons;
    }
    else if (!layer.regions().empty())
    {
        // Generate overhang / contact_polygons for non-raft layers.
        const Layer& lower_layer = *layer.lower_layer;
        const bool   has_enforcer = !annotations.enforcers_layers.empty() && !annotations.enforcers_layers[layer_id].empty();
        const ExPolygons& lower_layer_expolys = lower_layer.lslices;
        const ExPolygons& lower_layer_sharptails = lower_layer.sharp_tails;

        // Cache support trimming polygons derived from lower layer polygons, possible merged with "on build plate only" trimming polygons.
        auto slices_margin_update =
            [&slices_margin, &lower_layer, &lower_layer_polygons, buildplate_only, has_enforcer, &annotations, layer_id]
        (float slices_margin_offset, float no_interface_offset) {
            if (slices_margin.offset != slices_margin_offset) {
                slices_margin.offset = slices_margin_offset;
                slices_margin.polygons = (slices_margin_offset == 0.f) ?
                    lower_layer_polygons :
                    // What is the purpose of no_interface_offset? Likely to not trim the contact layer by lower layer regions that are too thin to extrude?
                    offset2(lower_layer.lslices, -no_interface_offset * 0.5f, slices_margin_offset + no_interface_offset * 0.5f, SUPPORT_SURFACES_OFFSET_PARAMETERS);
                if (buildplate_only && !annotations.buildplate_covered[layer_id].empty()) {
                    if (has_enforcer)
                        // Make a backup of trimming polygons before enforcing "on build plate only".
                        slices_margin.all_polygons = slices_margin.polygons;
                    // Trim the inflated contact surfaces by the top surfaces as well.
                    slices_margin.polygons = union_(slices_margin.polygons, annotations.buildplate_covered[layer_id]);
                }
            }
        };

        no_interface_offset = std::accumulate(layer.regions().begin(), layer.regions().end(), FLT_MAX,
            [](float acc, const LayerRegion* layerm) { return std::min(acc, float(layerm->flow(frExternalPerimeter).scaled_width())); });

        float lower_layer_offset = 0;
        for (LayerRegion* layerm : layer.regions()) {
            Polygons layerm_polygons = to_polygons(layerm->slices.surfaces);

            // Overhang polygons for this layer and region.
            Polygons diff_polygons = intersection(overhang_polygons, layerm_polygons);
            if (diff_polygons.empty())
                continue;

            // Let's define the required contact area by using a max gap of half the upper 
            // extrusion width and extending the area according to the configured margin.
            // We increment the area in steps because we don't want our support to overflow
            // on the other side of the object (if it's very thin).
            {
                //FIMXE 1) Make the offset configurable, 2) Make the Z span configurable.
                //FIXME one should trim with the layer span colliding with the support layer, this layer
                // may be lower than lower_layer, so the support area needed may need to be actually bigger!
                // For the same reason, the non-bridging support area may be smaller than the bridging support area!
                slices_margin_update(std::min(lower_layer_offset, float(scale_(gap_xy))), no_interface_offset);
                // Offset the contact polygons outside.
#if 0
                for (size_t i = 0; i < NUM_MARGIN_STEPS; ++ i) {
                    diff_polygons = diff(
                        offset(
                            diff_polygons,
                            scaled<float>(SUPPORT_MATERIAL_MARGIN / NUM_MARGIN_STEPS),
                            jtRound,
                            // round mitter limit
                            scale_(0.05)),
                        slices_margin.polygons);
                }
#else
                diff_polygons = diff(diff_polygons, slices_margin.polygons);
#endif
            }
            polygons_append(contact_polygons, diff_polygons);
        } // for each layer.region

        // Orca patch (support_top_contact_expansion): overhang_polygons already carry Normal support expansion
        // (top_contact_layers), but the loop above clips them to this layer's own regions, so the expansion survives only
        // in the layers below (projected from overhang_polygons). Keep it on the top contact as well: the whole
        // expanded overhang minus the lower layer, same trim as above.
        if (object_config.support_top_contact_expansion.value && object_config.support_expansion.value > 0 && !contact_polygons.empty()) {
            slices_margin_update(std::min(lower_layer_offset, float(scale_(gap_xy))), no_interface_offset);
            polygons_append(contact_polygons, diff(overhang_polygons, slices_margin.polygons));
        }

        if (has_enforcer)
            if (const Polygons& enforcer_polygons_src = annotations.enforcers_layers[layer_id]; !enforcer_polygons_src.empty()) {
                // Enforce supports (as if with 90 degrees of slope) for the regions covered by the enforcer meshes.
#ifdef SLIC3R_DEBUG
                ExPolygons enforcers_united = union_ex(enforcer_polygons_src);
#endif // SLIC3R_DEBUG
                enforcer_polygons = diff(intersection(layer.lslices, enforcer_polygons_src),
                    // Inflate just a tiny bit to avoid intersection of the overhang areas with the object.
                    expand(lower_layer_polygons, 0.05f * no_interface_offset, SUPPORT_SURFACES_OFFSET_PARAMETERS));
#ifdef SLIC3R_DEBUG
                SVG::export_expolygons(debug_out_path("support-top-contacts-enforcers-run%d-layer%d-z%f.svg", iRun, layer_id, layer.print_z),
                    { { layer.lslices,                                 { "layer.lslices",              "gray",   0.2f } },
                      { { union_ex(lower_layer_polygons) },            { "lower_layer_polygons",       "green",  0.5f } },
                      { enforcers_united,                              { "enforcers",                  "blue",   0.5f } },
                      { { union_safety_offset_ex(enforcer_polygons) }, { "new_contacts",               "red",    "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */
                if (!enforcer_polygons.empty()) {
                    polygons_append(overhang_polygons, enforcer_polygons);
                    slices_margin_update(std::min(lower_layer_offset, float(scale_(gap_xy))), no_interface_offset);
                    polygons_append(contact_polygons, diff(enforcer_polygons, slices_margin.all_polygons.empty() ? slices_margin.polygons : slices_margin.all_polygons));
                }
            }
    }

    return std::make_tuple(std::move(contact_polygons), std::move(enforcer_polygons), no_interface_offset);
}

// find the object layer that is closest to the {layer.bottom_z-gap_support_object} for top contact,
// or {layer.print_z+gap_object_support} for bottom contact
Layer* sync_gap_with_object_layer(const Layer& layer, const coordf_t gap_support_object, bool is_top_contact)
{
    // sync gap with the object layer height
    float gap_synced = 0;
    if (is_top_contact) {
        Layer* lower_layer = layer.lower_layer, * last_valid_gap_layer = layer.lower_layer;
        while (lower_layer && gap_synced < gap_support_object) {
            last_valid_gap_layer = lower_layer;
            gap_synced += lower_layer->height;
            lower_layer = lower_layer->lower_layer;

        }
        // maybe gap_synced is too large, find the nearest object layer (one layer above may be better)
        if (std::abs(gap_synced - last_valid_gap_layer->height - gap_support_object) < std::abs(gap_synced - gap_support_object)) {
            gap_synced -= last_valid_gap_layer->height;
            last_valid_gap_layer = last_valid_gap_layer->upper_layer;
        }
        lower_layer = last_valid_gap_layer;  // layer just below the last valid gap layer
        if (last_valid_gap_layer->lower_layer)
            lower_layer = last_valid_gap_layer->lower_layer;
        return lower_layer;
    }else{
        Layer* upper_layer = layer.upper_layer, * last_valid_gap_layer = layer.upper_layer;
        while (upper_layer && gap_synced < gap_support_object) {
            last_valid_gap_layer = upper_layer;
            gap_synced += upper_layer->height;
            upper_layer = upper_layer->upper_layer;
        }
        // maybe gap_synced is too large, find the nearest object layer (one layer above may be better)
        if (std::abs(gap_synced - last_valid_gap_layer->height - gap_support_object) < std::abs(gap_synced - gap_support_object)) {
            gap_synced -= last_valid_gap_layer->height;
            last_valid_gap_layer = last_valid_gap_layer->lower_layer;
        }
        if (gap_support_object > 0) {
            upper_layer = last_valid_gap_layer;  // layer just above the last valid gap layer
            if (last_valid_gap_layer->upper_layer)
                upper_layer = last_valid_gap_layer->upper_layer;
        }
        return upper_layer;
    }
}

// Allocate one, possibly two support contact layers.
// For "thick" overhangs, one support layer will be generated to support normal extrusions, the other to support the "thick" extrusions.
static inline std::pair<SupportGeneratorLayer*, SupportGeneratorLayer*> new_contact_layer(
    const PrintConfig                                   &print_config, 
    const PrintObjectConfig                             &object_config,
    const SlicingParameters                             &slicing_params,
    const coordf_t                                       support_layer_height_min,
    const Layer                                         &layer, 
    SupportGeneratorLayerStorage                        &layer_storage)
{
    double print_z, bottom_z, height;
    SupportGeneratorLayer* bridging_layer = nullptr;
    assert(layer.id() >= slicing_params.raft_layers());
    size_t layer_id = layer.id() - slicing_params.raft_layers();

    if (layer_id == 0) {
        // This is a raft contact layer sitting directly on the print bed.
        assert(slicing_params.has_raft());
        print_z  = slicing_params.raft_contact_top_z;
        bottom_z = slicing_params.raft_interface_top_z;
        height   = slicing_params.contact_raft_layer_height;
    } else if (slicing_params.zero_gap_interface_top) {
        // Align the contact surface height with a layer immediately below the supported layer.
        // Interface layer will be synchronized with the object.
        print_z  = layer.bottom_z();
        height   = layer.lower_layer->height;
        bottom_z = (layer_id == 1) ? slicing_params.object_print_z_min : layer.lower_layer->lower_layer->print_z;
    }
    else {
        // BBS: need to consider adaptive layer heights
        if (print_config.independent_support_layer_height) {
            print_z = layer.bottom_z() - slicing_params.gap_support_object;
            height = 0;
        }
        else {
            Layer* synced_layer = sync_gap_with_object_layer(layer, slicing_params.gap_support_object, true);
            print_z = synced_layer->print_z;
            height = synced_layer->height;
        }
        bottom_z = print_z - height;
        // Ignore this contact area if it's too low.
        // Don't want to print a layer below the first layer height as it may not stick well.
        //FIXME there may be a need for a single layer support, then one may decide to print it either as a bottom contact or a top contact
        // and it may actually make sense to do it with a thinner layer than the first layer height.
        if (print_z < slicing_params.first_print_layer_height - EPSILON) {
            // This contact layer is below the first layer height, therefore not printable. Don't support this surface.
            return std::pair<SupportGeneratorLayer*, SupportGeneratorLayer*>(nullptr, nullptr);
        }
        const bool     has_raft    = slicing_params.raft_layers() > 1;
        const coordf_t min_print_z = has_raft ? slicing_params.raft_contact_top_z : slicing_params.first_print_layer_height;
        if (print_z < min_print_z + support_layer_height_min) {
            // Align the layer with the 1st layer height or the raft contact layer.
            // With raft active, any contact layer below the raft_contact_top_z will be brought to raft_contact_top_z to extend the raft area.
            print_z  = min_print_z;
            bottom_z = has_raft ? slicing_params.raft_interface_top_z : 0;
            height   = has_raft ? slicing_params.contact_raft_layer_height : min_print_z;
        } else {
            // Don't know the height of the top contact layer yet. The top contact layer is printed with a normal flow and 
            // its height will be set adaptively later on.
        }

        // Contact layer will be printed with a normal flow, but
        // it will support layers printed with a bridging flow.
        if (object_config.thick_bridges && SupportMaterialInternal::has_bridging_extrusions(layer) && print_config.independent_support_layer_height) {
            coordf_t bridging_height = 0.;
            for (const LayerRegion* region : layer.regions())
                bridging_height += region->region().bridging_height_avg(print_config);
            bridging_height /= coordf_t(layer.regions().size());
            // BBS: align bridging height
            if (!print_config.independent_support_layer_height)
                bridging_height = std::ceil(bridging_height / object_config.layer_height - EPSILON) * object_config.layer_height;
            coordf_t bridging_print_z = layer.print_z - bridging_height - slicing_params.gap_support_object;
            if (bridging_print_z >= min_print_z) {
                // Not below the first layer height means this layer is printable.
                if (print_z < min_print_z + support_layer_height_min) {
                    // Align the layer with the 1st layer height or the raft contact layer.
                    bridging_print_z = min_print_z;
                }
                if (bridging_print_z < print_z - EPSILON) {
                    // Allocate the new layer.
                    bridging_layer = &layer_storage.allocate(SupporLayerType::TopContact);
                    bridging_layer->idx_object_layer_above = layer_id;
                    bridging_layer->print_z = bridging_print_z;
                    if (bridging_print_z == slicing_params.first_print_layer_height) {
                        bridging_layer->bottom_z = 0;
                        bridging_layer->height = slicing_params.first_print_layer_height;
                    } else {
                        // BBS: if independent_support_layer_height is not enabled, the support layer_height should be the same as layer height.
                        // Note that for this case, adaptive layer height must be disabled.
                        bridging_layer->height = print_config.independent_support_layer_height ? 0. : object_config.layer_height;
                        // Don't know the height yet.
                        bridging_layer->bottom_z = bridging_print_z - bridging_layer->height;
                    }
                }
            }
        }
    }

    SupportGeneratorLayer &new_layer = layer_storage.allocate(SupporLayerType::TopContact);
    new_layer.idx_object_layer_above = layer_id;
    new_layer.print_z  = print_z;
    new_layer.bottom_z = bottom_z;
    new_layer.height   = height;
    return std::make_pair(&new_layer, bridging_layer);
}

static inline void fill_contact_layer(
    SupportGeneratorLayer &new_layer,
    size_t                   layer_id,
    const SlicingParameters &slicing_params,
    const PrintObjectConfig &object_config,
    const SlicesMarginCache &slices_margin, 
    const Polygons          &overhang_polygons, 
    const Polygons          &contact_polygons, 
    const Polygons          &enforcer_polygons, 
    const Polygons          &lower_layer_polygons,
    const Flow              &support_material_flow,
    float                    no_interface_offset
#ifdef SLIC3R_DEBUG
    , size_t                 iRun,
    const Layer             &layer
#endif // SLIC3R_DEBUG
    )
{
    const SupportGridParams grid_params(object_config, support_material_flow);

    Polygons lower_layer_polygons_for_dense_interface_cache;
    auto lower_layer_polygons_for_dense_interface = [&lower_layer_polygons_for_dense_interface_cache, &lower_layer_polygons, no_interface_offset]() -> const Polygons& {
        if (lower_layer_polygons_for_dense_interface_cache.empty())
            lower_layer_polygons_for_dense_interface_cache = 
                //FIXME no_interface_offset * 0.6f offset is not quite correct, one shall derive it based on an angle thus depending on layer height.
            opening(lower_layer_polygons, no_interface_offset * 0.5f, no_interface_offset * (0.6f + 0.5f), SUPPORT_SURFACES_OFFSET_PARAMETERS);
        return lower_layer_polygons_for_dense_interface_cache;
    };

    // Stretch support islands into a grid, trim them. 
    SupportGridPattern support_grid_pattern(&contact_polygons, &slices_margin.polygons, grid_params);
    // 1) Contact polygons will be projected down. To keep the interface and base layers from growing, return a contour a tiny bit smaller than the grid cells.
    new_layer.contact_polygons = std::make_unique<Polygons>(support_grid_pattern.extract_support(grid_params.expansion_to_propagate, true
#ifdef SLIC3R_DEBUG
        , "top_contact_polygons", iRun, layer_id, layer.print_z
#endif // SLIC3R_DEBUG
        ));
    // 2) infill polygons, expand them by half the extrusion width + a tiny bit of extra.
    bool reduce_interfaces = object_config.support_style.value != smsSnug && layer_id > 0 && !slicing_params.zero_gap_interface_top;
    if (reduce_interfaces) {
        // Reduce the amount of dense interfaces: Do not generate dense interfaces below overhangs with 60% overhang of the extrusions.
        Polygons dense_interface_polygons = diff(overhang_polygons, lower_layer_polygons_for_dense_interface());
        if (! dense_interface_polygons.empty()) {
            dense_interface_polygons =
                diff(
                    // Regularize the contour.
                    expand(dense_interface_polygons, no_interface_offset * 0.1f),
                    slices_margin.polygons);
            // Support islands, to be stretched into a grid.
            //FIXME The regularization of dense_interface_polygons above may stretch dense_interface_polygons outside of the contact polygons,
            // thus some dense interface areas may not get supported. Trim the excess with contact_polygons at the following line.
            // See for example GH #4874.
            Polygons dense_interface_polygons_trimmed = intersection(dense_interface_polygons, *new_layer.contact_polygons);
            // Stretch support islands into a grid, trim them. 
            SupportGridPattern support_grid_pattern(&dense_interface_polygons_trimmed, &slices_margin.polygons, grid_params);
            new_layer.polygons = support_grid_pattern.extract_support(grid_params.expansion_to_slice, false
#ifdef SLIC3R_DEBUG
                , "top_contact_polygons2", iRun, layer_id, layer.print_z
#endif // SLIC3R_DEBUG
                );
    #ifdef SLIC3R_DEBUG
            SVG::export_expolygons(debug_out_path("support-top-contacts-final1-run%d-layer%d-z%f.svg", iRun, layer_id, layer.print_z),
                { { { union_ex(lower_layer_polygons) },               { "lower_layer_polygons",       "gray",   0.2f } },
                    { { union_ex(*new_layer.contact_polygons) },      { "new_layer.contact_polygons", "yellow", 0.5f } },
                    { { union_ex(slices_margin.polygons) },           { "slices_margin_cached",       "blue",   0.5f } },
                    { { union_ex(dense_interface_polygons) },         { "dense_interface_polygons",   "green",  0.5f } },
                    { { union_safety_offset_ex(new_layer.polygons) }, { "new_layer.polygons",         "red",    "black", "", scaled<coord_t>(0.1f), 0.5f } } });
            //support_grid_pattern.serialize(debug_out_path("support-top-contacts-final-run%d-layer%d-z%f.bin", iRun, layer_id, layer.print_z));
            SVG::export_expolygons(debug_out_path("support-top-contacts-final2-run%d-layer%d-z%f.svg", iRun, layer_id, layer.print_z),
                { { { union_ex(lower_layer_polygons) },               { "lower_layer_polygons",       "gray",   0.2f } },
                    { { union_ex(*new_layer.contact_polygons) },      { "new_layer.contact_polygons", "yellow", 0.5f } },
                    { { union_ex(contact_polygons) },                 { "contact_polygons",           "blue",   0.5f } },
                    { { union_ex(dense_interface_polygons) },         { "dense_interface_polygons",   "green",  0.5f } },
                    { { union_safety_offset_ex(new_layer.polygons) }, { "new_layer.polygons",         "red",    "black", "", scaled<coord_t>(0.1f), 0.5f } } });
    #endif /* SLIC3R_DEBUG */
        }
    } else {
        new_layer.polygons = support_grid_pattern.extract_support(grid_params.expansion_to_slice, true
#ifdef SLIC3R_DEBUG
            , "top_contact_polygons3", iRun, layer_id, layer.print_z
#endif // SLIC3R_DEBUG
            );
    }

    if (! enforcer_polygons.empty() && ! slices_margin.all_polygons.empty() && layer_id > 0) {
        // Support enforcers used together with support enforcers. The support enforcers need to be handled separately from the rest of the support.
        
        SupportGridPattern support_grid_pattern(&enforcer_polygons, &slices_margin.all_polygons, grid_params);
        // 1) Contact polygons will be projected down. To keep the interface and base layers from growing, return a contour a tiny bit smaller than the grid cells.
        new_layer.enforcer_polygons = std::make_unique<Polygons>(support_grid_pattern.extract_support(grid_params.expansion_to_propagate, true
#ifdef SLIC3R_DEBUG
            , "top_contact_polygons4", iRun, layer_id, layer.print_z
#endif // SLIC3R_DEBUG
            ));
        Polygons new_polygons;
        bool needs_union = ! new_layer.polygons.empty();
        if (reduce_interfaces) {
            // 2) infill polygons, expand them by half the extrusion width + a tiny bit of extra.
            // Reduce the amount of dense interfaces: Do not generate dense interfaces below overhangs with 60% overhang of the extrusions.
            Polygons dense_interface_polygons = diff(enforcer_polygons, lower_layer_polygons_for_dense_interface());
            if (! dense_interface_polygons.empty()) {
                dense_interface_polygons =
                    diff(
                        // Regularize the contour.
                        expand(dense_interface_polygons, no_interface_offset * 0.1f),
                        slices_margin.all_polygons);
                // Support islands, to be stretched into a grid.
                //FIXME The regularization of dense_interface_polygons above may stretch dense_interface_polygons outside of the contact polygons,
                // thus some dense interface areas may not get supported. Trim the excess with contact_polygons at the following line.
                // See for example GH #4874.
                Polygons dense_interface_polygons_trimmed = intersection(dense_interface_polygons, *new_layer.enforcer_polygons);
                SupportGridPattern support_grid_pattern(&dense_interface_polygons_trimmed, &slices_margin.all_polygons, grid_params);
                // Extend the polygons to extrude with the contact polygons of support enforcers.
                new_polygons = support_grid_pattern.extract_support(grid_params.expansion_to_slice, false
    #ifdef SLIC3R_DEBUG
                    , "top_contact_polygons5", iRun, layer_id, layer.print_z
    #endif // SLIC3R_DEBUG
                    );
            }
        } else {
            new_polygons = support_grid_pattern.extract_support(grid_params.expansion_to_slice, true
    #ifdef SLIC3R_DEBUG
                , "top_contact_polygons6", iRun, layer_id, layer.print_z
    #endif // SLIC3R_DEBUG
                );
        }
        append(new_layer.polygons, std::move(new_polygons));
        if (needs_union)
            new_layer.polygons = union_(new_layer.polygons);
    }

#ifdef SLIC3R_DEBUG
    SVG::export_expolygons(debug_out_path("support-top-contacts-final0-run%d-layer%d-z%f.svg", iRun, layer_id, layer.print_z),
        { { { union_ex(lower_layer_polygons) },               { "lower_layer_polygons",       "gray",   0.2f } },
            { { union_ex(*new_layer.contact_polygons) },      { "new_layer.contact_polygons", "yellow", 0.5f } },
            { { union_ex(contact_polygons) },                 { "contact_polygons",           "blue",   0.5f } },
            { { union_ex(overhang_polygons) },                { "overhang_polygons",          "green",  0.5f } },
            { { union_safety_offset_ex(new_layer.polygons) }, { "new_layer.polygons",         "red",    "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */

    // Even after the contact layer was expanded into a grid, some of the contact islands may be too tiny to be extruded.
    // Remove those tiny islands from new_layer.polygons and new_layer.contact_polygons.
                    
    // Store the overhang polygons.
    // The overhang polygons are used in the path generator for planning of the contact loops.
    // if (this->has_contact_loops()). Compared to "polygons", "overhang_polygons" are snug.
    new_layer.overhang_polygons = std::make_unique<Polygons>(std::move(overhang_polygons));
    if (! enforcer_polygons.empty())
        new_layer.enforcer_polygons = std::make_unique<Polygons>(std::move(enforcer_polygons));
}

// Merge close contact layers conservatively: If two layers are closer than the minimum allowed print layer height (the min_layer_height parameter),
// the top contact layer is merged into the bottom contact layer.
static void merge_contact_layers(const SlicingParameters &slicing_params, double support_layer_height_min, SupportGeneratorLayersPtr &layers)
{
    // Sort the layers, as one layer may produce bridging and non-bridging contact layers with different print_z.
    std::sort(layers.begin(), layers.end(), [](const SupportGeneratorLayer *l1, const SupportGeneratorLayer *l2) { return l1->print_z < l2->print_z; });

    int i = 0;
    int k = 0;
    {
        // Find the span of layers, which are to be printed at the first layer height.
        int j = 0;
        for (; j < (int)layers.size() && layers[j]->print_z < slicing_params.first_print_layer_height + support_layer_height_min - EPSILON; ++ j);
        if (j > 0) {
            // Merge the layers layers (0) to (j - 1) into the layers[0].
            SupportGeneratorLayer &dst = *layers.front();
            for (int u = 1; u < j; ++ u)
                dst.merge(std::move(*layers[u]));
            // Snap the first layer to the 1st layer height.
            dst.print_z  = slicing_params.first_print_layer_height;
            dst.height   = slicing_params.first_print_layer_height;
            dst.bottom_z = 0;
            ++ k;
        }
        i = j;
    }
    for (; i < int(layers.size()); ++ k) {
        // Find the span of layers closer than m_support_layer_height_min.
        int j = i + 1;
        coordf_t zmax = layers[i]->print_z + support_layer_height_min + EPSILON;
        for (; j < (int)layers.size() && layers[j]->print_z < zmax; ++ j) ;
        if (i + 1 < j) {
            // Merge the layers layers (i + 1) to (j - 1) into the layers[i].
            SupportGeneratorLayer &dst = *layers[i];
            for (int u = i + 1; u < j; ++ u)
                dst.merge(std::move(*layers[u]));
        }
        if (k < i)
            layers[k] = layers[i];
        i = j;
    }
    if (k < (int)layers.size())
        layers.erase(layers.begin() + k, layers.end());
}


struct OverhangCluster {
    std::map<int, std::vector<ExPolygon*>> layer_overhangs;
    ExPolygons merged_overhangs_dilated;
    int min_layer = 1e7;
    int max_layer = 0;
    coordf_t offset_scaled = 0;
    bool is_cantilever = false;
    bool is_sharp_tail = false;
    bool is_small_overhang = false;

    OverhangCluster(ExPolygon* overhang, int layer_nr, coordf_t offset_scaled) {
        this->offset_scaled = offset_scaled;
        insert(overhang, layer_nr);
    }

    void insert(ExPolygon* overhang_new, int layer_nr) {
        if (layer_overhangs.find(layer_nr) != layer_overhangs.end()) {
            layer_overhangs[layer_nr].push_back(overhang_new);
        }
        else {
            layer_overhangs.emplace(layer_nr, std::vector<ExPolygon*>{ overhang_new });
        }
        ExPolygons overhang_dilated = offset_scaled > EPSILON ? offset_ex(*overhang_new, offset_scaled) : ExPolygons{ *overhang_new };
        if (!overhang_dilated.empty())
            merged_overhangs_dilated = union_ex(merged_overhangs_dilated, overhang_dilated);
        min_layer = std::min(min_layer, layer_nr);
        max_layer = std::max(max_layer, layer_nr);
    }

    int height() {
        return max_layer - min_layer + 1;
    }

    bool intersects(const ExPolygon& overhang_new, int layer_nr) {
        if (layer_nr < 1)
            return false;

        //auto it = layer_overhangs.find(layer_nr - 1);
        //if (it == layer_overhangs.end())
        //    return false;
        //ExPolygons overhangs_lower;
        //for (ExPolygon* poly : it->second) {
        //    overhangs_lower.push_back(*poly);
        //}
        if (layer_nr<min_layer - 1 || layer_nr>max_layer + 1)
            return false;
        const ExPolygons overhang_dilated = offset_ex(overhang_new, offset_scaled);
        return overlaps(overhang_dilated, merged_overhangs_dilated);
    }
};

static OverhangCluster* add_overhang(std::vector<OverhangCluster>& clusters, ExPolygon* overhang, int layer_nr, coordf_t offset_scaled) {
    OverhangCluster* cluster = nullptr;
    bool found = false;
    for (int i = 0; i < clusters.size(); i++) {
        auto cluster_i = &clusters[i];
        if (cluster_i->intersects(*overhang, layer_nr)) {
            cluster_i->insert(overhang, layer_nr);
            cluster = cluster_i;
            break;
        }
    }
    if (!cluster) {
        cluster = &clusters.emplace_back(overhang, layer_nr, offset_scaled);
    }
    return cluster;
};

// Generate top contact layers supporting overhangs.
// For a soluble interface material synchronize the layer heights with the object, otherwise leave the layer height undefined.
// If supports over bed surface only are requested, don't generate contact layers over an object.
SupportGeneratorLayersPtr PrintObjectSupportMaterial::top_contact_layers(
    const PrintObject &object, const std::vector<Polygons> &buildplate_covered, SupportGeneratorLayerStorage &layer_storage,
    std::vector<Polygons> &overhangs_to_hold) const
{
#ifdef SLIC3R_DEBUG
    static int iRun = 0;
    ++ iRun; 
    #define SLIC3R_IRUN , iRun
#endif /* SLIC3R_DEBUG */

    overhangs_to_hold.assign(object.layer_count(), Polygons());

    // BBS: tree support is selected so normal supports need not be generated.
    // Note we still need to go through the following steps if support is disabled but raft is enabled.
    if (m_object_config->enable_support.value && (m_object_config->support_type.value != stNormalAuto && m_object_config->support_type.value != stNormal)) {
        return SupportGeneratorLayersPtr();
    }

    // Slice support enforcers / support blockers.
    SupportAnnotations annotations(object, buildplate_covered);
    // Orca patch: faces painted as support blocker also block the overhangs within their zones.
    if (this->has_support())
        annotations.blocked_zones = support_blocked_zones(object, support_blocked_zone_clearance(m_support_params));

    // Output layers, sorted by top Z.
    SupportGeneratorLayersPtr contact_out;

    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::top_contact_layers() in parallel - start";
    // Determine top contact areas.
    // If generating raft only (no support), only calculate top contact areas for the 0th layer.
    // If having a raft, start with 0th layer, otherwise with 1st layer.
    // Note that layer_id < layer->id when raft_layers > 0 as the layer->id incorporates the raft layers.
    // So layer_id == 0 means first object layer and layer->id == 0 means first print layer if there are no explicit raft layers.
    size_t num_layers = this->has_support() ? object.layer_count() : 1;
    // For each overhang layer, two supporting layers may be generated: One for the overhangs extruded with a bridging flow, 
    // and the other for the overhangs extruded with a normal flow.
    contact_out.assign(num_layers * 2, nullptr);

    std::vector<ExPolygons> overhangs_per_layers(num_layers);
    // Orca patch: how many of a layer's overhangs detect_overhangs() returned. Normal support expansion is added to
    // these only, below, not to the sharp tail extensions appended after them (never expanded).
    std::vector<size_t>     num_detected_overhangs(num_layers, 0);
    size_t layer_id_start = this->has_raft() ? 0 : 1;
     // main part of overhang detection can be parallel
    tbb::parallel_for(tbb::blocked_range<size_t>(layer_id_start, num_layers),
        [&](const tbb::blocked_range<size_t>& range) {
            for (size_t layer_id = range.begin(); layer_id < range.end(); layer_id++) {
                const Layer& layer = *object.layers()[layer_id];
                Polygons            lower_layer_polygons = (layer_id == 0) ? Polygons() : to_polygons(object.layers()[layer_id - 1]->lslices);

                overhangs_per_layers[layer_id] = detect_overhangs(layer, layer_id, lower_layer_polygons, *m_print_config, *m_object_config, annotations, m_support_params.gap_xy
#ifdef SLIC3R_DEBUG
                    , iRun
#endif // SLIC3R_DEBUG
                );
                num_detected_overhangs[layer_id] = overhangs_per_layers[layer_id].size();

                if (object.print()->canceled())
                    break;
            }
        }
    ); // end tbb::parallel_for

    if (object.print()->canceled())
        return SupportGeneratorLayersPtr();

    // check if the sharp tails should be extended higher
    bool detect_first_sharp_tail_only = false;
    const coordf_t extrusion_width = m_object_config->line_width.get_abs_value(nozzle_diameter_for_filament(object.print()->config(), object.config().support_interface_filament, object.print()->is_BBL_printer()));
    const coordf_t extrusion_width_scaled = scale_(extrusion_width);
    if (is_auto(m_object_config->support_type.value) && g_config_support_sharp_tails && !detect_first_sharp_tail_only) {
        for (size_t layer_nr = layer_id_start; layer_nr < num_layers; layer_nr++) {
            if (object.print()->canceled())
                break;

            const Layer* layer = object.get_layer(layer_nr);
            const Layer* lower_layer = layer->lower_layer;
            if (!lower_layer)
                continue;

            // BBS detect sharp tail
            const ExPolygons& lower_layer_sharptails = lower_layer->sharp_tails;
            const auto& lower_layer_sharptails_height = lower_layer->sharp_tails_height;
            for (const ExPolygon& expoly : layer->lslices) {
                bool  is_sharp_tail = false;
                float accum_height = layer->height;
                do {
                    // 2. something below
                    // check whether this is above a sharp tail region.

                    // 2.1 If no sharp tail below, this is considered as common region.
                    ExPolygons supported_by_lower = intersection_ex({ expoly }, lower_layer_sharptails);
                    if (supported_by_lower.empty()) {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.2 If sharp tail below, check whether it support this region enough.
#if 0
                    // judge by area isn't reliable, failure cases include 45 degree rotated cube
                    float       supported_area = area(supported_by_lower);
                    if (supported_area > area_thresh_well_supported) {
                        is_sharp_tail = false;
                        break;
                    }
#endif
                    BoundingBox bbox = get_extents(supported_by_lower);
                    if (bbox.size().x() > length_thresh_well_supported && bbox.size().y() > length_thresh_well_supported) {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.3 check whether sharp tail exceed the max height
                    for (size_t i = 0; i < lower_layer_sharptails_height.size();i++) {
                        if (lower_layer_sharptails[i].overlaps(expoly)) {
                            accum_height += lower_layer_sharptails_height[i];
                            break;
                        }
                    }
                    if (accum_height > sharp_tail_max_support_height) {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.4 if the area grows fast than threshold, it get connected to other part or
                    // it has a sharp slop and will be auto supported.
                    ExPolygons new_overhang_expolys = diff_ex({ expoly }, lower_layer_sharptails);
                    Point size_diff = get_extents(new_overhang_expolys).size() - get_extents(lower_layer_sharptails).size();
                    if (size_diff.both_comp(Point(scale_(5), scale_(5)), ">") || !offset_ex(new_overhang_expolys, -5.0 * extrusion_width_scaled).empty()) {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.5 mark the expoly as sharptail
                    is_sharp_tail = true;
                } while (0);

                if (is_sharp_tail) {
                    ExPolygons overhang = diff_ex({ expoly }, lower_layer->lslices);
                    layer->sharp_tails.push_back(expoly);
                    layer->sharp_tails_height.push_back( accum_height );

                    // Apply the "support blockers".
                    if (!annotations.blockers_layers.empty() && !annotations.blockers_layers[layer_nr].empty()) {
                        const auto& blocker = annotations.blockers_layers[layer_nr];
                        overhang            = diff_ex(overhang, blocker);
                    }
                    // Orca patch: nor inside the zone of a painted support blocker.
                    if (!annotations.blocked_zones.empty() && !annotations.blocked_zones[layer_nr].empty())
                        overhang = diff_ex(overhang, annotations.blocked_zones[layer_nr]);

                    append(overhangs_per_layers[layer_nr], overhang);
                }

            }
        }
    }

    if (object.print()->canceled())
        return SupportGeneratorLayersPtr();

    // BBS group overhang clusters
    const bool config_remove_small_overhangs = m_object_config->support_remove_small_overhang.value;
    if (config_remove_small_overhangs) {
        std::vector<OverhangCluster> clusters;
      double fw_scaled = scale_(extrusion_width);
        std::set<ExPolygon*> removed_overhang;

        for (size_t layer_id = layer_id_start; layer_id < num_layers; layer_id++) {
            const Layer* layer = object.get_layer(layer_id);
            for (auto& overhang : overhangs_per_layers[layer_id]) {
                OverhangCluster* cluster = add_overhang(clusters, &overhang, layer_id, fw_scaled);
                if (overlaps({ overhang }, layer->cantilevers))
                    cluster->is_cantilever = true;
            }
        }

        for (OverhangCluster& cluster : clusters) {
            // 3. check whether the small overhang is sharp tail
            cluster.is_sharp_tail = false;
            for (size_t layer_id = cluster.min_layer; layer_id <= cluster.max_layer; layer_id++) {
                const Layer* layer = object.get_layer(layer_id);
                if (overlaps(layer->sharp_tails, cluster.merged_overhangs_dilated)) {
                    cluster.is_sharp_tail = true;
                    break;
                }
            }

            if (!cluster.is_sharp_tail && !cluster.is_cantilever) {
                // 2. check overhang cluster size is small
                cluster.is_small_overhang = false;
                auto erode1 = offset_ex(cluster.merged_overhangs_dilated, -1.0 * fw_scaled);
                Point bbox_sz = get_extents(erode1).size();
                if (bbox_sz.x() < 2 * fw_scaled || bbox_sz.y() < 2 * fw_scaled) {
                    cluster.is_small_overhang = true;
                }
            }

#ifdef SUPPORT_TREE_DEBUG_TO_SVG
            const Layer* layer1 = object.get_layer(cluster.min_layer);
            BoundingBox bbox = get_extents(cluster.merged_overhangs_dilated);
            bbox.merge(get_extents(layer1->lslices));
            SVG svg(format("SVG/overhangCluster_%s_%s_tail=%s_cantilever=%s_small=%s.svg", cluster.min_layer, layer1->print_z, cluster.is_sharp_tail, cluster.is_cantilever, cluster.is_small_overhang), bbox);
            if (svg.is_opened()) {
                svg.draw(layer1->lslices, "red");
                svg.draw(cluster.merged_overhangs_dilated, "blue");
            }
#endif

            // 5. remove small overhangs
            if (cluster.is_small_overhang) {
                for (auto overhangs : cluster.layer_overhangs) {
                    for (auto* poly : overhangs.second)
                        removed_overhang.insert(poly);
                }
            }
        }

        for (size_t layer_id = layer_id_start; layer_id < num_layers; layer_id++) {
            auto& layer_overhangs = overhangs_per_layers[layer_id];
            if (layer_overhangs.empty())
                continue;

            for (int poly_idx = 0; poly_idx < layer_overhangs.size(); poly_idx++) {
                auto* overhang = &layer_overhangs[poly_idx];
                if (removed_overhang.find(overhang) != removed_overhang.end()) {
                    overhang->clear();
                }
            }
        }
    }

    // Orca patch: the overhangs support holds up, as detected (no expansion), see drop_support_without_support_below().
    for (size_t layer_id = layer_id_start; layer_id < num_layers; ++ layer_id)
        for (const ExPolygon &overhang : overhangs_per_layers[layer_id])
            if (! overhang.contour.points.empty())
                polygons_append(overhangs_to_hold[layer_id], to_polygons(overhang));

    // Orca patch: Normal support expansion, moved here from detect_overhangs(). Added there, every overhang was at
    // least two expansions wide by the time "Remove small overhangs" measured it above, so with an expansion that
    // filter removed nothing: each sliver of an overhang (sharp vertical edges, thin wall tips, XY compensation steps)
    // became a blob of support two expansions across, holding nothing up (2026-12-08, Body6, expansion 1 mm: pads and
    // specks of interface filament in an open bore on 22 layers). Small overhangs are measured as detected; what is
    // left gets the expansion. The first object layer on a raft (layer 0) never had it.
    if (const float xy_expansion = float(scale_(m_object_config->support_expansion.value)); xy_expansion != 0)
        for (size_t layer_id = std::max<size_t>(layer_id_start, 1); layer_id < num_layers; ++ layer_id) {
            ExPolygons  &overhangs  = overhangs_per_layers[layer_id];
            const size_t num_detected = std::min(num_detected_overhangs[layer_id], overhangs.size());
            if (num_detected == 0)
                continue;
            Polygons detected;
            for (size_t i = 0; i < num_detected; ++ i)
                if (! overhangs[i].contour.points.empty())
                    polygons_append(detected, to_polygons(overhangs[i]));
            ExPolygons expanded;
            if (! detected.empty())
                expanded = union_ex(expand(detected, xy_expansion, SUPPORT_SURFACES_OFFSET_PARAMETERS));
            expanded.insert(expanded.end(), std::make_move_iterator(overhangs.begin() + num_detected), std::make_move_iterator(overhangs.end()));
            overhangs = std::move(expanded);
        }

    if (object.print()->canceled())
        return SupportGeneratorLayersPtr();

    for (size_t layer_id = layer_id_start; layer_id < num_layers; layer_id++) {
        const Layer& layer = *object.layers()[layer_id];
        Polygons            overhang_polygons = to_polygons(overhangs_per_layers[layer_id]);
        Polygons            lower_layer_polygons = (layer_id == 0) ? Polygons() : to_polygons(object.layers()[layer_id - 1]->lslices);
        SlicesMarginCache   slices_margin;

        auto [contact_polygons, enforcer_polygons, no_interface_offset] =
            detect_contacts(layer, layer_id, overhang_polygons, lower_layer_polygons, *m_print_config, *m_object_config, annotations, slices_margin, m_support_params.gap_xy_interface
#ifdef SLIC3R_DEBUG
                , iRun
#endif // SLIC3R_DEBUG
            );
        // Orca patch: painted enforcers are held up as well.
        polygons_append(overhangs_to_hold[layer_id], enforcer_polygons);

        // Now apply the contact areas to the layer where they need to be made.
        if (!contact_polygons.empty() || !overhang_polygons.empty()) {
            // Allocate the two empty layers.
            auto [new_layer, bridging_layer] = new_contact_layer(*m_print_config, *m_object_config, m_slicing_params, m_support_params.support_layer_height_min, layer, layer_storage);
            if (new_layer) {
                // Fill the non-bridging layer with polygons.
                fill_contact_layer(*new_layer, layer_id, m_slicing_params,
                    *m_object_config, slices_margin, overhang_polygons, contact_polygons, enforcer_polygons, lower_layer_polygons,
                    m_support_params.support_material_flow, no_interface_offset
#ifdef SLIC3R_DEBUG
                    , iRun, layer
#endif // SLIC3R_DEBUG
                );
                // Insert new layer even if there is no interface generated: Likely the support angle is not steep enough to require dense interface,
                // however generating a sparse support will be useful for the object stability.
                // if (! new_layer->polygons.empty())
                contact_out[layer_id * 2] = new_layer;
                if (bridging_layer != nullptr) {
                    bridging_layer->polygons = new_layer->polygons;
                    bridging_layer->contact_polygons = std::make_unique<Polygons>(*new_layer->contact_polygons);
                    bridging_layer->overhang_polygons = std::make_unique<Polygons>(*new_layer->overhang_polygons);
                    if (new_layer->enforcer_polygons)
                        bridging_layer->enforcer_polygons = std::make_unique<Polygons>(*new_layer->enforcer_polygons);
                    contact_out[layer_id * 2 + 1] = bridging_layer;
                }
            }
        }
    }

    // Compress contact_out, remove the nullptr items.
    remove_nulls(contact_out);

    // Merge close contact layers conservatively: If two layers are closer than the minimum allowed print layer height (the min_layer_height parameter),
    // the top contact layer is merged into the bottom contact layer.
    merge_contact_layers(m_slicing_params, m_support_params.support_layer_height_min, contact_out);

    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::top_contact_layers() in parallel - end";

    return contact_out;
}

// Find the bottom contact layers above the top surfaces of this layer.
static inline SupportGeneratorLayer* detect_bottom_contacts(
    const SlicingParameters                          &slicing_params,
    const SupportParameters                          &support_params,
    const PrintObject                                &object,
    const Layer                                      &layer,
    // Existing top contact layers, to which this newly created bottom contact layer will be snapped to guarantee a minimum layer height.
    const SupportGeneratorLayersPtr    &top_contacts,
    // First top contact layer index overlapping with this new bottom interface layer.
    size_t                                            contact_idx,
    // To allocate a new layer from.
    SupportGeneratorLayerStorage                     &layer_storage,
    // To trim the support areas above this bottom interface layer with this newly created bottom interface layer.
    std::vector<Polygons>                            &layer_support_areas,
    // Support areas projected from top to bottom, starting with top support interfaces.
    const Polygons                                   &supports_projected
#ifdef SLIC3R_DEBUG
    , size_t                                          iRun
    , const Polygons                                 &polygons_new
#endif // SLIC3R_DEBUG
    )
{
    Polygons top = collect_region_slices_by_type(layer, stTop);
#ifdef SLIC3R_DEBUG
    SVG::export_expolygons(debug_out_path("support-bottom-layers-raw-%d-%lf.svg", iRun, layer.print_z),
        { { { union_ex(top) },                                { "top",            "blue",    0.5f } },
            { { union_safety_offset_ex(supports_projected) }, { "overhangs",      "magenta", 0.5f } },
            { layer.lslices,                                  { "layer.lslices",  "green",   0.5f } },
            { { union_safety_offset_ex(polygons_new) },       { "polygons_new",   "red", "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */

    // Now find whether any projection of the contact surfaces above layer.print_z not yet supported by any 
    // top surfaces above layer.print_z falls onto this top surface. 
    // Touching are the contact surfaces supported exclusively by this top surfaces.
    // Don't use a safety offset as it has been applied during insertion of polygons.
    if (top.empty())
        return nullptr;

    Polygons touching = intersection(top, supports_projected);
    if (touching.empty())
        return nullptr;

    assert(layer.id() >= slicing_params.raft_layers());
    size_t layer_id  = layer.id() - slicing_params.raft_layers();

    // Allocate a new bottom contact layer.
    SupportGeneratorLayer &layer_new = layer_storage.allocate_unguarded(SupporLayerType::BottomContact);
    // Grow top surfaces so that interface and support generation are generated
    // with some spacing from object - it looks we don't need the actual
    // top shapes so this can be done here
    Layer* upper_layer = layer.upper_layer;
    if (object.print()->config().independent_support_layer_height) {
        // If the layer is extruded with no bridging flow, support just the normal extrusions.
        layer_new.height = slicing_params.zero_gap_interface_bottom ?
            // Align the interface layer with the object's layer height.
            upper_layer->height :
            // Place a bridge flow interface layer or the normal flow interface layer over the top surface.
            support_params.support_material_bottom_interface_flow.height();
        layer_new.print_z = slicing_params.zero_gap_interface_bottom ? upper_layer->print_z :
            layer.print_z + layer_new.height + slicing_params.gap_object_support;
    }
    else {
        upper_layer = sync_gap_with_object_layer(layer, slicing_params.gap_object_support, false);
        layer_new.height = upper_layer->height;
        layer_new.print_z = upper_layer->print_z;
    }
    layer_new.bottom_z = layer.print_z;
    layer_new.idx_object_layer_below = layer_id;
    layer_new.bridging = !slicing_params.zero_gap_interface_bottom && object.config().thick_bridges;
    //FIXME how much to inflate the bottom surface, as it is being extruded with a bridging flow? The following line uses a normal flow.
    layer_new.polygons = expand(touching, float(support_params.support_material_flow.scaled_width()), SUPPORT_SURFACES_OFFSET_PARAMETERS);

    if (!slicing_params.zero_gap_interface_bottom) {
        // Walk the top surfaces, snap the top of the new bottom surface to the closest top of the top surface,
        // so there will be no support surfaces generated with thickness lower than m_support_layer_height_min.
        for (size_t top_idx = size_t(std::max<int>(0, contact_idx));
            top_idx < top_contacts.size() && top_contacts[top_idx]->print_z < layer_new.print_z + support_params.support_layer_height_min + EPSILON;
            ++ top_idx) {
            if (top_contacts[top_idx]->print_z > layer_new.print_z - support_params.support_layer_height_min - EPSILON) {
                // A top layer has been found, which is close to the new bottom layer.
                coordf_t diff = layer_new.print_z - top_contacts[top_idx]->print_z;
                assert(std::abs(diff) <= support_params.support_layer_height_min + EPSILON);
                if (diff > 0.F) {
                    if (layer_new.height - diff > support_params.support_layer_height_min) {
                        // The top contact layer is below this layer. Make the bridging layer thinner to align with the existing top layer.
                        assert(diff < layer_new.height + EPSILON);
                        assert(layer_new.height - diff >= support_params.support_layer_height_min - EPSILON);
                        layer_new.print_z = top_contacts[top_idx]->print_z;
                        layer_new.height -= diff;
                    }
                    else {
                        // BBS: The trimmed layer height is smaller than support_layer_height_min. Walk to the next top contact layer.
                        continue;
                    }
                }
                else {
                    // The top contact layer is above this layer. One may either make this layer thicker or thinner.
                    // By making the layer thicker, one will decrease the number of discrete layers with the price of extruding a bit too thick bridges.
                    // By making the layer thinner, one adds one more discrete layer.
                    layer_new.print_z = top_contacts[top_idx]->print_z;
                    layer_new.height -= diff;
                }
                break;
            }
        }
    }

#ifdef SLIC3R_DEBUG
    Slic3r::SVG::export_expolygons(
        debug_out_path("support-bottom-contacts-%d-%lf.svg", iRun, layer_new.print_z),
        union_ex(layer_new.polygons));
#endif /* SLIC3R_DEBUG */

    // Trim the already created base layers above the current layer intersecting with the new bottom contacts layer.
    //FIXME Maybe this is no more needed, as the overlapping base layers are trimmed by the bottom layers at the final stage?
    touching = expand(touching, float(SCALED_EPSILON));
    for (int layer_id_above = layer_id + 1; layer_id_above < int(object.total_layer_count()); ++ layer_id_above) {
        const Layer &layer_above = *object.layers()[layer_id_above];
        if (layer_above.print_z > layer_new.print_z - EPSILON)
            break;
        if (Polygons &above = layer_support_areas[layer_id_above]; ! above.empty()) {
#ifdef SLIC3R_DEBUG
            SVG::export_expolygons(debug_out_path("support-support-areas-raw-before-trimming-%d-with-%f-%lf.svg", iRun, layer.print_z, layer_above.print_z),
                { { { union_ex(touching) },              { "touching", "blue", 0.5f } },
                    { { union_safety_offset_ex(above) }, { "above",    "red", "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */
            above = diff(above, touching);
#ifdef SLIC3R_DEBUG
            Slic3r::SVG::export_expolygons(
                debug_out_path("support-support-areas-raw-after-trimming-%d-with-%f-%lf.svg", iRun, layer.print_z, layer_above.print_z),
                union_ex(above));
#endif /* SLIC3R_DEBUG */
        }
    }

    return &layer_new;
}

// Belt printer: detect bottom contacts where support meets the belt floor plane.
// Modeled on detect_bottom_contacts() but uses the belt plane polygon instead of stTop surfaces.
static inline SupportGeneratorLayer* detect_belt_floor_bottom_contacts(
    const SlicingParameters                          &slicing_params,
    const SupportParameters                          &support_params,
    const PrintConfig                                &print_config,
    const PrintObject                                &object,
    const Layer                                      &layer,
    // Existing top contact layers, for snapping.
    const SupportGeneratorLayersPtr                  &top_contacts,
    size_t                                            contact_idx,
    SupportGeneratorLayerStorage                     &layer_storage,
    std::vector<Polygons>                            &layer_support_areas,
    const Polygons                                   &supports_projected)
{
    // Compute the belt surface polygon at this layer's Z.
    Polygons belt_surface = belt_floor_surface_polygon(slicing_params, print_config, object, layer.print_z);
    if (belt_surface.empty())
        return nullptr;

    // Find where projected support overlaps the belt surface.
    Polygons touching = intersection(belt_surface, supports_projected);
    if (touching.empty())
        return nullptr;

    assert(layer.id() >= slicing_params.raft_layers());
    size_t layer_id = layer.id() - slicing_params.raft_layers();

    // Allocate a new bottom contact layer resting on the belt plane.
    SupportGeneratorLayer &layer_new = layer_storage.allocate_unguarded(SupporLayerType::BottomContact);

    // No object layer to sync with -- compute heights directly from flow parameters.
    layer_new.height  = support_params.support_material_bottom_interface_flow.height();
    layer_new.print_z = layer.print_z + layer_new.height + slicing_params.gap_object_support;
    layer_new.bottom_z = layer.print_z;
    layer_new.idx_object_layer_below = layer_id;
    layer_new.bridging = ! slicing_params.zero_gap_interface_bottom && object.config().thick_bridges;
    layer_new.polygons = expand(touching, float(support_params.support_material_flow.scaled_width()), SUPPORT_SURFACES_OFFSET_PARAMETERS);

    if (! slicing_params.zero_gap_interface_bottom) {
        // Snap to nearby top contact layers to avoid very thin support layers.
        for (size_t top_idx = size_t(std::max<int>(0, int(contact_idx)));
            top_idx < top_contacts.size() && top_contacts[top_idx]->print_z < layer_new.print_z + support_params.support_layer_height_min + EPSILON;
            ++ top_idx) {
            if (top_contacts[top_idx]->print_z > layer_new.print_z - support_params.support_layer_height_min - EPSILON) {
                coordf_t diff = layer_new.print_z - top_contacts[top_idx]->print_z;
                assert(std::abs(diff) <= support_params.support_layer_height_min + EPSILON);
                if (diff > 0.F) {
                    if (layer_new.height - diff > support_params.support_layer_height_min) {
                        layer_new.print_z = top_contacts[top_idx]->print_z;
                        layer_new.height -= diff;
                    } else {
                        continue;
                    }
                } else {
                    layer_new.print_z = top_contacts[top_idx]->print_z;
                    layer_new.height -= diff;
                }
                break;
            }
        }
    }

    // Trim the already created base layers above this belt contact.
    touching = expand(touching, float(SCALED_EPSILON));
    for (int layer_id_above = int(layer_id) + 1; layer_id_above < int(object.total_layer_count()); ++ layer_id_above) {
        const Layer &layer_above = *object.layers()[layer_id_above];
        if (layer_above.print_z > layer_new.print_z - EPSILON)
            break;
        if (Polygons &above = layer_support_areas[layer_id_above]; ! above.empty())
            above = diff(above, touching);
    }

    return &layer_new;
}

// Returns polygons to print + polygons to propagate downwards.
// Called twice: First for normal supports, possibly trimmed by "on build plate only", second for support enforcers not trimmed by "on build plate only".
static inline std::pair<Polygons, Polygons> project_support_to_grid(const Layer &layer, const SupportGridParams &grid_params, const Polygons &overhangs, Polygons *layer_buildplate_covered
#ifdef SLIC3R_DEBUG 
    , size_t iRun, size_t layer_id, const char *debug_name
#endif /* SLIC3R_DEBUG */
)
{
    // Remove the areas that touched from the projection that will continue on next, lower, top surfaces.
//            Polygons trimming = union_(to_polygons(layer.slices), touching, true);
    Polygons trimming = layer_buildplate_covered ? std::move(*layer_buildplate_covered) : offset(layer.lslices, float(SCALED_EPSILON));
    Polygons overhangs_projection = diff(overhangs, trimming);

#ifdef SLIC3R_DEBUG
    SVG::export_expolygons(debug_out_path("support-support-areas-%s-raw-%d-%lf.svg", debug_name, iRun, layer.print_z),
        { { { union_ex(trimming) },                           { "trimming",               "blue", 0.5f } },
          { { union_safety_offset_ex(overhangs_projection) }, { "overhangs_projection",   "red", "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */

    remove_sticks(overhangs_projection);
    remove_degenerate(overhangs_projection);

#ifdef SLIC3R_DEBUG
    SVG::export_expolygons(debug_out_path("support-support-areas-%s-raw-cleaned-%d-%lf.svg", debug_name, iRun, layer.print_z),
        { { { union_ex(trimming) },              { "trimming",             "blue", 0.5f } },
          { { union_ex(overhangs_projection) },  { "overhangs_projection", "red", "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */

    SupportGridPattern support_grid_pattern(&overhangs_projection, &trimming, grid_params);
    tbb::task_group task_group_inner;

    std::pair<Polygons, Polygons> out;

    // 1) Cache the slice of a support volume. The support volume is expanded by 1/2 of support material flow spacing
    // to allow a placement of suppot zig-zag snake along the grid lines.
    task_group_inner.run([&grid_params, &support_grid_pattern, &out
#ifdef SLIC3R_DEBUG 
        , &layer, layer_id, iRun, debug_name
#endif /* SLIC3R_DEBUG */
    ] {
            out.first = support_grid_pattern.extract_support(grid_params.expansion_to_slice, true
#ifdef SLIC3R_DEBUG
                , (std::string(debug_name) + "_support_area").c_str(), iRun, layer_id, layer.print_z
#endif // SLIC3R_DEBUG
            );
#ifdef SLIC3R_DEBUG
            Slic3r::SVG::export_expolygons(
                debug_out_path("support-layer_support_area-gridded-%s-%d-%lf.svg", debug_name, iRun, layer.print_z),
                union_ex(out.first));
#endif /* SLIC3R_DEBUG */
        });

    // 2) Support polygons will be projected down. To keep the interface and base layers from growing, return a contour a tiny bit smaller than the grid cells.
    task_group_inner.run([&grid_params, &support_grid_pattern, &out
#ifdef SLIC3R_DEBUG 
        , &layer, layer_id, &overhangs_projection, &trimming, iRun, debug_name
#endif /* SLIC3R_DEBUG */
    ] {
            out.second = support_grid_pattern.extract_support(grid_params.expansion_to_propagate, true
#ifdef SLIC3R_DEBUG
                , "support_projection", iRun, layer_id, layer.print_z
#endif // SLIC3R_DEBUG
            );
#ifdef SLIC3R_DEBUG
            Slic3r::SVG::export_expolygons(
                debug_out_path("support-projection_new-gridded-%d-%lf.svg", iRun, layer.print_z),
                union_ex(out.second));
#endif /* SLIC3R_DEBUG */
#ifdef SLIC3R_DEBUG
            SVG::export_expolygons(debug_out_path("support-projection_new-gridded-%d-%lf.svg", iRun, layer.print_z),
                { { { union_ex(trimming) },                             { "trimming",               "gray", 0.5f } },
                    { { union_safety_offset_ex(overhangs_projection) }, { "overhangs_projection",   "blue", 0.5f } },
                    { { union_safety_offset_ex(out.second) },           { "projection_new", "red",  "black", "", scaled<coord_t>(0.1f), 0.5f } } });
#endif /* SLIC3R_DEBUG */
        });

    task_group_inner.wait();
    return out;
}

// Generate bottom contact layers supporting the top contact layers.
// For a soluble interface material synchronize the layer heights with the object, 
// otherwise set the layer height to a bridging flow of a support interface nozzle.
SupportGeneratorLayersPtr PrintObjectSupportMaterial::bottom_contact_layers_and_layer_support_areas(
    const PrintObject &object, const SupportGeneratorLayersPtr &top_contacts, std::vector<Polygons> &buildplate_covered, 
    SupportGeneratorLayerStorage &layer_storage, std::vector<Polygons> &layer_support_areas) const
{
    if (top_contacts.empty())
        return SupportGeneratorLayersPtr();

#ifdef SLIC3R_DEBUG
    static size_t s_iRun = 0;
    size_t iRun = s_iRun ++;
#endif /* SLIC3R_DEBUG */

    //FIXME higher expansion_to_slice here? why?
    //const auto   expansion_to_slice = m_support_material_flow.scaled_spacing() / 2 + 25;
    const SupportGridParams grid_params(*m_object_config, m_support_params.support_material_flow);
    const bool buildplate_only = ! buildplate_covered.empty();
    const bool has_belt_floor  = std::abs(m_slicing_params.belt_floor_shear_factor) > EPSILON;

    // Allocate empty surface areas, one per object layer.
    layer_support_areas.assign(object.total_layer_count(), Polygons());

    // find object top surfaces
    // we'll use them to clip our support and detect where does it stick
    SupportGeneratorLayersPtr bottom_contacts;

    // There is some support to be built, if there are non-empty top surfaces detected.
    // Sum of unsupported contact areas above the current layer.print_z.
    Polygons  overhangs_projection;
    // Sum of unsupported enforcer contact areas above the current layer.print_z.
    // Only used if "supports on build plate only" is enabled and both automatic and support enforcers are enabled.
    Polygons  enforcers_projection;
    // Last top contact layer visited when collecting the projection of contact areas.
    int       contact_idx = int(top_contacts.size()) - 1;
    for (int layer_id = int(object.total_layer_count()) - 2; layer_id >= 0; -- layer_id) {
        BOOST_LOG_TRIVIAL(trace) << "Support generator - bottom_contact_layers - layer " << layer_id;
        const Layer &layer = *object.get_layer(layer_id);
        // Collect projections of all contact areas above or at the same level as this top surface.
#ifdef SLIC3R_DEBUG
        Polygons polygons_new;
        Polygons enforcers_new;
#endif // SLIC3R_DEBUG
        for (; contact_idx >= 0 && top_contacts[contact_idx]->print_z > layer.print_z - EPSILON; -- contact_idx) {
            SupportGeneratorLayer &top_contact = *top_contacts[contact_idx];
#ifndef SLIC3R_DEBUG
            Polygons polygons_new;
            Polygons enforcers_new;
#endif // SLIC3R_DEBUG
            // Contact surfaces are expanded away from the object, trimmed by the object.
            // Use a slight positive offset to overlap the touching regions.
#if 0
            // Merge and collect the contact polygons. The contact polygons are inflated, but not extended into a grid form.
            polygons_append(polygons_new,  offset(*top_contact.contact_polygons,  SCALED_EPSILON));
            if (top_contact.enforcer_polygons)
                polygons_append(enforcers_new, offset(*top_contact.enforcer_polygons, SCALED_EPSILON));
#else
            // Consume the contact_polygons. The contact polygons are already expanded into a grid form, and they are a tiny bit smaller
            // than the grid cells.
            polygons_append(polygons_new,  std::move(*top_contact.contact_polygons));
            if (top_contact.enforcer_polygons)
                polygons_append(enforcers_new, std::move(*top_contact.enforcer_polygons));
#endif
            // These are the overhang surfaces. They are touching the object and they are not expanded away from the object.
            // Use a slight positive offset to overlap the touching regions.
            polygons_append(polygons_new, expand(*top_contact.overhang_polygons, float(SCALED_EPSILON)));
            polygons_append(overhangs_projection, union_(polygons_new));
            polygons_append(enforcers_projection, enforcers_new);
        }
        if (overhangs_projection.empty() && enforcers_projection.empty())
            continue;

        // Overhangs_projection will be filled in asynchronously, move it away.
        Polygons overhangs_projection_raw = union_(std::move(overhangs_projection));
        Polygons enforcers_projection_raw = union_(std::move(enforcers_projection));

        tbb::task_group task_group;
        const Polygons &overhangs_for_bottom_contacts = buildplate_only ? enforcers_projection_raw : overhangs_projection_raw;
        if (! overhangs_for_bottom_contacts.empty())
            // Find the bottom contact layers above the top surfaces of this layer,
            // and also detect belt floor contacts if belt mode is active.
            task_group.run([this, &object, &layer, &top_contacts, contact_idx, &layer_storage, &layer_support_areas, &bottom_contacts, &overhangs_for_bottom_contacts, has_belt_floor
    #ifdef SLIC3R_DEBUG
                , iRun, &polygons_new
    #endif // SLIC3R_DEBUG
                ] {
                    // Find the bottom contact layers above the top surfaces of this layer.
                    SupportGeneratorLayer *layer_new = detect_bottom_contacts(
                        m_slicing_params, m_support_params, object, layer, top_contacts, contact_idx, layer_storage, layer_support_areas, overhangs_for_bottom_contacts
#ifdef SLIC3R_DEBUG
                        , iRun, polygons_new
#endif // SLIC3R_DEBUG
                    );
                    if (layer_new)
                        bottom_contacts.push_back(layer_new);
                    // Belt floor phantom surface: detect where support meets the belt plane.
                    if (has_belt_floor) {
                        SupportGeneratorLayer *belt_layer = detect_belt_floor_bottom_contacts(
                            m_slicing_params, m_support_params, *m_print_config, object,
                            layer, top_contacts, contact_idx, layer_storage,
                            layer_support_areas, overhangs_for_bottom_contacts);
                        if (belt_layer)
                            bottom_contacts.push_back(belt_layer);
                    }
                });

        Polygons &layer_support_area = layer_support_areas[layer_id];
        Polygons *layer_buildplate_covered = buildplate_covered.empty() ? nullptr : &buildplate_covered[layer_id];
        // Filtering the propagated support columns to two extrusions, overlapping by maximum 20%.
//        float column_propagation_filtering_radius = scaled<float>(0.8 * 0.5 * (m_support_params.support_material_flow.spacing() + m_support_params.support_material_flow.width()));
        task_group.run([&grid_params, &overhangs_projection, &overhangs_projection_raw, &layer, &layer_support_area, layer_buildplate_covered /* , column_propagation_filtering_radius */
#ifdef SLIC3R_DEBUG 
            , iRun, layer_id
#endif /* SLIC3R_DEBUG */
            ] {
                // buildplate_covered[layer_id] will be consumed here.
                std::tie(layer_support_area, overhangs_projection) = project_support_to_grid(layer, grid_params, overhangs_projection_raw, layer_buildplate_covered
#ifdef SLIC3R_DEBUG 
                    , iRun, layer_id, "general"
#endif /* SLIC3R_DEBUG */
                );
                // When propagating support areas downwards, stop propagating the support column if it becomes too thin to be printable.
                //overhangs_projection = opening(overhangs_projection, column_propagation_filtering_radius);
            });

        Polygons layer_support_area_enforcers;
        if (! enforcers_projection.empty())
            // Project the enforcers polygons downwards, don't trim them with the "buildplate only" polygons.
            task_group.run([&grid_params, &enforcers_projection, &enforcers_projection_raw, &layer, &layer_support_area_enforcers
#ifdef SLIC3R_DEBUG 
                , iRun, layer_id
#endif /* SLIC3R_DEBUG */
            ]{
                std::tie(layer_support_area_enforcers, enforcers_projection) = project_support_to_grid(layer, grid_params, enforcers_projection_raw, nullptr
#ifdef SLIC3R_DEBUG 
                    , iRun, layer_id, "enforcers"
#endif /* SLIC3R_DEBUG */
                );
            });

        task_group.wait();

        // Belt floor: clip projections and support areas so support doesn't
        // propagate below the belt plane.
        if (has_belt_floor) {
            Polygons valid_region = belt_floor_valid_region_polygon(
                m_slicing_params, *m_print_config, object, layer.print_z);
            if (! valid_region.empty()) {
                if (! overhangs_projection.empty())
                    overhangs_projection = intersection(overhangs_projection, valid_region);
                if (! enforcers_projection.empty())
                    enforcers_projection = intersection(enforcers_projection, valid_region);
                if (! layer_support_area.empty())
                    layer_support_area = intersection(layer_support_area, valid_region);
                if (! layer_support_area_enforcers.empty())
                    layer_support_area_enforcers = intersection(layer_support_area_enforcers, valid_region);
            }
        }

        if (! layer_support_area_enforcers.empty()) {
            if (layer_support_area.empty())
                layer_support_area = std::move(layer_support_area_enforcers);
            else
                layer_support_area = union_(layer_support_area, layer_support_area_enforcers);
        }
    } // over all layers downwards

    std::reverse(bottom_contacts.begin(), bottom_contacts.end());
    trim_support_layers_by_object(object, bottom_contacts, m_slicing_params.gap_support_object, m_slicing_params.gap_object_support, m_support_params.gap_xy_interface,
        0., this->interface_sharp_tail_gap());
    trim_support_layers_by_belt_floor(m_slicing_params, *m_print_config, object, bottom_contacts);
    return bottom_contacts;
}

// Trim the top_contacts layers with the bottom_contacts layers if they overlap, so there would not be enough vertical space for both of them.
void PrintObjectSupportMaterial::trim_top_contacts_by_bottom_contacts(
    const PrintObject &object, const SupportGeneratorLayersPtr &bottom_contacts, SupportGeneratorLayersPtr &top_contacts) const
{
    tbb::parallel_for(tbb::blocked_range<int>(0, int(top_contacts.size())),
        [&bottom_contacts, &top_contacts](const tbb::blocked_range<int>& range) {
            int idx_bottom_overlapping_first = -2;
            // For all top contact layers, counting downwards due to the way idx_higher_or_equal caches the last index to avoid repeated binary search.
            for (int idx_top = range.end() - 1; idx_top >= range.begin(); -- idx_top) {
                SupportGeneratorLayer &layer_top = *top_contacts[idx_top];
                // Find the first bottom layer overlapping with layer_top.
                idx_bottom_overlapping_first = idx_lower_or_equal(bottom_contacts, idx_bottom_overlapping_first, [&layer_top](const SupportGeneratorLayer *layer_bottom){ return layer_bottom->bottom_print_z() - EPSILON <= layer_top.bottom_z; });
                // For all top contact layers overlapping with the thick bottom contact layer:
                for (int idx_bottom_overlapping = idx_bottom_overlapping_first; idx_bottom_overlapping >= 0; -- idx_bottom_overlapping) {
                    const SupportGeneratorLayer &layer_bottom = *bottom_contacts[idx_bottom_overlapping];
                    assert(layer_bottom.bottom_print_z() - EPSILON <= layer_top.bottom_z);
                    if (layer_top.print_z < layer_bottom.print_z + EPSILON) {
                        // Layers overlap. Trim layer_top with layer_bottom.
                        layer_top.polygons = diff(layer_top.polygons, layer_bottom.polygons);
                    } else
                        break;
                }
            }
        });
}

SupportGeneratorLayersPtr PrintObjectSupportMaterial::raft_and_intermediate_support_layers(
    const PrintObject   &object,
    const SupportGeneratorLayersPtr   &bottom_contacts,
    const SupportGeneratorLayersPtr   &top_contacts,
    SupportGeneratorLayerStorage      &layer_storage) const
{
    SupportGeneratorLayersPtr intermediate_layers;

    // Collect and sort the extremes (bottoms of the top contacts and tops of the bottom contacts).
    SupportGeneratorLayersPtr extremes;
    extremes.reserve(top_contacts.size() + bottom_contacts.size());
    for (size_t i = 0; i < top_contacts.size(); ++ i)
        // Bottoms of the top contact layers. In case of non-soluble supports,
        // the top contact layer thickness is not known yet.
        extremes.push_back(top_contacts[i]);
    for (size_t i = 0; i < bottom_contacts.size(); ++ i)
        // Tops of the bottom contact layers.
        extremes.push_back(bottom_contacts[i]);
    if (extremes.empty())
        return intermediate_layers;

    auto layer_extreme_lower = [](const SupportGeneratorLayer *l1, const SupportGeneratorLayer *l2) {
        coordf_t z1 = l1->extreme_z();
        coordf_t z2 = l2->extreme_z();
        // If the layers are aligned, return the top contact surface first.
        return z1 < z2 || (z1 == z2 && l1->layer_type == SupporLayerType::TopContact && l2->layer_type == SupporLayerType::BottomContact);
    };
    std::sort(extremes.begin(), extremes.end(), layer_extreme_lower);

    assert(extremes.empty() || 
        (extremes.front()->extreme_z() > m_slicing_params.raft_interface_top_z - EPSILON && 
          (m_slicing_params.raft_layers() == 1 || // only raft contact layer
           extremes.front()->layer_type == SupporLayerType::TopContact || // first extreme is a top contact layer
           extremes.front()->extreme_z() > m_slicing_params.first_print_layer_height - EPSILON)));

    bool synchronize = this->synchronize_layers();

#ifdef _DEBUG
    // Verify that the extremes are separated by m_support_layer_height_min.
    for (size_t i = 1; i < extremes.size(); ++ i) {
        assert(extremes[i]->extreme_z() - extremes[i-1]->extreme_z() == 0. ||
               extremes[i]->extreme_z() - extremes[i-1]->extreme_z() > m_support_params.support_layer_height_min - EPSILON);
        assert(extremes[i]->extreme_z() - extremes[i-1]->extreme_z() > 0. ||
               extremes[i]->layer_type == extremes[i-1]->layer_type ||
               (extremes[i]->layer_type == SupporLayerType::BottomContact && extremes[i - 1]->layer_type == SupporLayerType::TopContact));
    }
#endif

    // Generate intermediate layers.
    // The first intermediate layer is the same as the 1st layer if there is no raft,
    // or the bottom of the first intermediate layer is aligned with the bottom of the raft contact layer.
    // Intermediate layers are always printed with a normal extrusion flow (non-bridging).
    size_t idx_layer_object = 0;
    size_t idx_extreme_first = 0;
    if (! extremes.empty() && std::abs(extremes.front()->extreme_z() - m_slicing_params.raft_interface_top_z) < EPSILON) {
        // This is a raft contact layer, its height has been decided in this->top_contact_layers().
        // Ignore this layer when calculating the intermediate support layers.
        assert(extremes.front()->layer_type == SupporLayerType::TopContact);
        ++ idx_extreme_first;
    }
    for (size_t idx_extreme = idx_extreme_first; idx_extreme < extremes.size(); ++ idx_extreme) {
        SupportGeneratorLayer      *extr2  = extremes[idx_extreme];
        coordf_t      extr2z = extr2->extreme_z();
        if (std::abs(extr2z - m_slicing_params.first_print_layer_height) < EPSILON) {
            // This is a bottom of a synchronized (or soluble) top contact layer, its height has been decided in this->top_contact_layers().
            assert(extr2->layer_type == SupporLayerType::TopContact);
            assert(std::abs(extr2->bottom_z - m_slicing_params.first_print_layer_height) < EPSILON);
            assert(extr2->print_z >= m_slicing_params.first_print_layer_height + m_support_params.support_layer_height_min - EPSILON);
            if (intermediate_layers.empty() || intermediate_layers.back()->print_z < m_slicing_params.first_print_layer_height) {
                SupportGeneratorLayer &layer_new = layer_storage.allocate(SupporLayerType::Intermediate);
                layer_new.bottom_z = 0.;
                layer_new.print_z  = m_slicing_params.first_print_layer_height;
                layer_new.height   = m_slicing_params.first_print_layer_height;
                intermediate_layers.push_back(&layer_new);
            }
            continue;
        }
        assert(extr2z >= m_slicing_params.raft_interface_top_z + EPSILON);
        assert(extr2z >= m_slicing_params.first_print_layer_height + EPSILON);
        SupportGeneratorLayer      *extr1  = (idx_extreme == idx_extreme_first) ? nullptr : extremes[idx_extreme - 1];
        // Fuse a support layer firmly to the raft top interface (not to the raft contacts).
        coordf_t      extr1z = (extr1 == nullptr) ? m_slicing_params.raft_interface_top_z : extr1->extreme_z();
        assert(extr2z >= extr1z);
        assert(extr2z > extr1z || (extr1 != nullptr && extr2->layer_type == SupporLayerType::BottomContact));
        if (std::abs(extr1z) < EPSILON) {
            // This layer interval starts with the 1st layer. Print the 1st layer using the prescribed 1st layer thickness.
            // assert(! m_slicing_params.has_raft()); RaftingEdition: unclear where the issue is: assert fails with 1-layer raft & base supports
            assert(intermediate_layers.empty() || intermediate_layers.back()->print_z <= m_slicing_params.first_print_layer_height);
            // At this point only layers above first_print_layer_heigth + EPSILON are expected as the other cases were captured earlier.
            assert(extr2z >= m_slicing_params.first_print_layer_height + EPSILON);
            // Generate a new intermediate layer.
            SupportGeneratorLayer &layer_new = layer_storage.allocate(SupporLayerType::Intermediate);
            layer_new.bottom_z = 0.;
            layer_new.print_z  = extr1z = m_slicing_params.first_print_layer_height;
            layer_new.height   = extr1z;
            intermediate_layers.push_back(&layer_new);
            // Continue printing the other layers up to extr2z.
        }
        coordf_t      dist   = extr2z - extr1z;
        assert(dist >= 0.);
        if (dist == 0.)
            continue;
        // The new layers shall be at least m_support_layer_height_min thick.
        assert(dist >= m_support_params.support_layer_height_min - EPSILON);
        if (synchronize) {
            // Emit support layers synchronized with the object layers.
            // Find the first object layer, which has its print_z in this support Z range.
            while (idx_layer_object < object.layers().size() && object.layers()[idx_layer_object]->print_z < extr1z + EPSILON)
                ++ idx_layer_object;
            if (idx_layer_object == 0 && extr1z == m_slicing_params.raft_interface_top_z) {
                // Insert one base support layer below the object.
                SupportGeneratorLayer &layer_new = layer_storage.allocate(SupporLayerType::Intermediate);
                layer_new.print_z  = m_slicing_params.object_print_z_min;
                layer_new.bottom_z = m_slicing_params.raft_interface_top_z;
                layer_new.height   = layer_new.print_z - layer_new.bottom_z;
                intermediate_layers.push_back(&layer_new);
            }
            // Emit all intermediate support layers synchronized with object layers up to extr2z.
            for (; idx_layer_object < object.layers().size() && object.layers()[idx_layer_object]->print_z < extr2z + EPSILON; ++ idx_layer_object) {
                SupportGeneratorLayer &layer_new = layer_storage.allocate(SupporLayerType::Intermediate);
                layer_new.print_z  = object.layers()[idx_layer_object]->print_z;
                layer_new.height   = object.layers()[idx_layer_object]->height;
                layer_new.bottom_z = (idx_layer_object > 0) ? object.layers()[idx_layer_object - 1]->print_z : (layer_new.print_z - layer_new.height);
                assert(intermediate_layers.empty() || intermediate_layers.back()->print_z < layer_new.print_z + EPSILON);
                intermediate_layers.push_back(&layer_new);
            }
        } else {
            // ORCA: Bias by EPSILON so a gap effectively equal to
            // max_suport_layer_height is not split by floating-point noise.
            size_t n_layers_extra = size_t(ceil((dist - EPSILON) / m_slicing_params.max_suport_layer_height));
            assert(n_layers_extra > 0);
            coordf_t      step   = dist / coordf_t(n_layers_extra);
            if (extr1 != nullptr && extr1->layer_type == SupporLayerType::TopContact &&
                extr1->print_z + m_support_params.support_layer_height_min > extr1->bottom_z + step) {
                // The bottom extreme is a bottom of a top surface. Ensure that the gap 
                // between the 1st intermediate layer print_z and extr1->print_z is not too small.
                assert(extr1->bottom_z + m_support_params.support_layer_height_min < extr1->print_z + EPSILON);
                // Generate the first intermediate layer.
                SupportGeneratorLayer &layer_new = layer_storage.allocate(SupporLayerType::Intermediate);
                layer_new.bottom_z = extr1->bottom_z;
                layer_new.print_z  = extr1z = extr1->print_z;
                layer_new.height   = extr1->height;
                intermediate_layers.push_back(&layer_new);
                dist = extr2z - extr1z;
                // ORCA: Recalculate with the same EPSILON bias after re-anchoring at the top
                // contact layer so near-equal gaps do not gain an extra split here either.
                n_layers_extra = size_t(ceil((dist - EPSILON) / m_slicing_params.max_suport_layer_height));
                if (n_layers_extra == 0)
                    continue;
                // Continue printing the other layers up to extr2z.
                step = dist / coordf_t(n_layers_extra);
            }
            if (!m_slicing_params.zero_gap_interface_top && extr2->layer_type == SupporLayerType::TopContact) {
                // This is a top interface layer, which does not have a height assigned yet. Do it now.
                assert(extr2->height == 0.);
                assert(extr1z > m_slicing_params.first_print_layer_height - EPSILON);
                extr2->height = step;
                extr2->bottom_z = extr2z = extr2->print_z - step;
                if (-- n_layers_extra == 0)
                    continue;
            }
            coordf_t extr2z_large_steps = extr2z;
            // Take the largest allowed step in the Z axis until extr2z_large_steps is reached.
            for (size_t i = 0; i < n_layers_extra; ++ i) {
                SupportGeneratorLayer &layer_new = layer_storage.allocate(SupporLayerType::Intermediate);
                if (i + 1 == n_layers_extra) {
                    // Last intermediate layer added. Align the last entered layer with extr2z_large_steps exactly.
                    layer_new.bottom_z = (i == 0) ? extr1z : intermediate_layers.back()->print_z;
                    layer_new.print_z = extr2z_large_steps;
                    layer_new.height = layer_new.print_z - layer_new.bottom_z;
                }
                else {
                    // Intermediate layer, not the last added.
                    layer_new.height = step;
                    layer_new.bottom_z = extr1z + i * step;
                    layer_new.print_z = layer_new.bottom_z + step;
                }
                assert(intermediate_layers.empty() || intermediate_layers.back()->print_z <= layer_new.print_z);
                intermediate_layers.push_back(&layer_new);
            }
        }
    }

#ifdef _DEBUG
    for (size_t i = 0; i < top_contacts.size(); ++i)
        assert(top_contacts[i]->height > 0.);
#endif /* _DEBUG */
    
    return intermediate_layers;
}

// At this stage there shall be intermediate_layers allocated between bottom_contacts and top_contacts, but they have no polygons assigned.
// Also the bottom/top_contacts shall have a layer thickness assigned already.
void PrintObjectSupportMaterial::generate_base_layers(
    const PrintObject   &object,
    const SupportGeneratorLayersPtr   &bottom_contacts,
    const SupportGeneratorLayersPtr   &top_contacts,
    SupportGeneratorLayersPtr         &intermediate_layers,
    const std::vector<Polygons> &layer_support_areas) const
{
#ifdef SLIC3R_DEBUG
    static int iRun = 0;
#endif /* SLIC3R_DEBUG */

    if (top_contacts.empty())
        // No top contacts -> no intermediate layers will be produced.
        return;

    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::generate_base_layers() in parallel - start";
    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, intermediate_layers.size()),
        [&object, &bottom_contacts, &top_contacts, &intermediate_layers, &layer_support_areas](const tbb::blocked_range<size_t>& range) {
            // index -2 means not initialized yet, -1 means intialized and decremented to 0 and then -1.
            int idx_top_contact_above           = -2;
            int idx_bottom_contact_overlapping  = -2;
            int idx_object_layer_above          = -2;
            // Counting down due to the way idx_lower_or_equal caches indices to avoid repeated binary search over the complete sequence.
            for (int idx_intermediate = int(range.end()) - 1; idx_intermediate >= int(range.begin()); -- idx_intermediate)
            {
                BOOST_LOG_TRIVIAL(trace) << "Support generator - generate_base_layers - creating layer " << 
                    idx_intermediate << " of " << intermediate_layers.size();
                SupportGeneratorLayer &layer_intermediate = *intermediate_layers[idx_intermediate];
                // Layers must be sorted by print_z. 
                assert(idx_intermediate == 0 || layer_intermediate.print_z >= intermediate_layers[idx_intermediate - 1]->print_z);

                // Find a top_contact layer touching the layer_intermediate from above, if any, and collect its polygons into polygons_new.
                // New polygons for layer_intermediate.
                Polygons polygons_new;

                // Use the precomputed layer_support_areas. "idx_object_layer_above": above means above since the last iteration, not above after this call.
                idx_object_layer_above = idx_lower_or_equal(object.layers().begin(), object.layers().end(), idx_object_layer_above,
                    [&layer_intermediate](const Layer* layer) { return layer->print_z <= layer_intermediate.print_z + EPSILON; });

                // Polygons to trim polygons_new.
                Polygons polygons_trimming; 

                // Trimming the base layer with any overlapping top layer.
                // Following cases are recognized:
                // 1) top.bottom_z >= base.top_z -> No overlap, no trimming needed.
                // 2) base.bottom_z >= top.print_z -> No overlap, no trimming needed.
                // 3) base.print_z > top.print_z  && base.bottom_z >= top.bottom_z -> Overlap, which will be solved inside generate_toolpaths() by reducing the base layer height where it overlaps the top layer. No trimming needed here.
                // 4) base.print_z > top.bottom_z && base.bottom_z < top.bottom_z -> Base overlaps with top.bottom_z. This must not happen.
                // 5) base.print_z <= top.print_z  && base.bottom_z >= top.bottom_z -> Base is fully inside top. Trim base by top.
                idx_top_contact_above = idx_lower_or_equal(top_contacts, idx_top_contact_above, 
                    [&layer_intermediate](const SupportGeneratorLayer *layer){ return layer->bottom_z <= layer_intermediate.print_z - EPSILON; });
                // Collect all the top_contact layer intersecting with this layer.
                for (int idx_top_contact_overlapping = idx_top_contact_above; idx_top_contact_overlapping >= 0; -- idx_top_contact_overlapping) {
                    SupportGeneratorLayer &layer_top_overlapping = *top_contacts[idx_top_contact_overlapping];
                    if (layer_top_overlapping.print_z < layer_intermediate.bottom_z + EPSILON)
                        break;
                    // Base must not overlap with top.bottom_z.
                    assert(! (layer_intermediate.print_z > layer_top_overlapping.bottom_z + EPSILON && layer_intermediate.bottom_z < layer_top_overlapping.bottom_z - EPSILON));
                    if (layer_intermediate.print_z <= layer_top_overlapping.print_z + EPSILON && layer_intermediate.bottom_z >= layer_top_overlapping.bottom_z - EPSILON)
                        // Base is fully inside top. Trim base by top.
                        polygons_append(polygons_trimming, layer_top_overlapping.polygons);
                }

                if (idx_object_layer_above < 0) {
                    // layer_support_areas are synchronized with object layers and they contain projections of the contact layers above them.
                    // This intermediate layer is not above any object layer, thus there is no information in layer_support_areas about
                    // towers supporting contact layers intersecting the first object layer. Project these contact layers now.
                    polygons_new = layer_support_areas.front();
                    double first_layer_z = object.layers().front()->print_z;
                    for (int i = idx_top_contact_above + 1; i < int(top_contacts.size()); ++ i) {
                        SupportGeneratorLayer &contacts = *top_contacts[i];
                        if (contacts.print_z > first_layer_z + EPSILON)
                            break;
                        assert(contacts.bottom_z > layer_intermediate.print_z - EPSILON);
                        polygons_append(polygons_new, contacts.polygons);
                    }
                } else
                    polygons_new = layer_support_areas[idx_object_layer_above];

                // Trimming the base layer with any overlapping bottom layer.
                // Following cases are recognized:
                // 1) bottom.bottom_z >= base.top_z -> No overlap, no trimming needed.
                // 2) base.bottom_z >= bottom.print_z -> No overlap, no trimming needed.
                // 3) base.print_z > bottom.bottom_z && base.bottom_z < bottom.bottom_z -> Overlap, which will be solved inside generate_toolpaths() by reducing the bottom layer height where it overlaps the base layer. No trimming needed here.
                // 4) base.print_z > bottom.print_z  && base.bottom_z >= bottom.print_z -> Base overlaps with bottom.print_z. This must not happen.
                // 5) base.print_z <= bottom.print_z && base.bottom_z >= bottom.bottom_z -> Base is fully inside top. Trim base by top.
                idx_bottom_contact_overlapping = idx_lower_or_equal(bottom_contacts, idx_bottom_contact_overlapping, 
                    [&layer_intermediate](const SupportGeneratorLayer *layer){ return layer->bottom_print_z() <= layer_intermediate.print_z - EPSILON; });
                // Collect all the bottom_contacts layer intersecting with this layer.
                for (int i = idx_bottom_contact_overlapping; i >= 0; -- i) {
                    SupportGeneratorLayer &layer_bottom_overlapping = *bottom_contacts[i];
                    if (layer_bottom_overlapping.print_z < layer_intermediate.bottom_print_z() + EPSILON)
                        break; 
                    // Base must not overlap with bottom.top_z.
                    assert(! (layer_intermediate.print_z > layer_bottom_overlapping.print_z + EPSILON && layer_intermediate.bottom_z < layer_bottom_overlapping.print_z - EPSILON));
                    if (layer_intermediate.print_z <= layer_bottom_overlapping.print_z + EPSILON && layer_intermediate.bottom_z >= layer_bottom_overlapping.bottom_print_z() - EPSILON)
                        // Base is fully inside bottom. Trim base by bottom.
                        polygons_append(polygons_trimming, layer_bottom_overlapping.polygons);
                }

        #ifdef SLIC3R_DEBUG
                {
                    BoundingBox bbox = get_extents(polygons_new);
                    bbox.merge(get_extents(polygons_trimming));
                    ::Slic3r::SVG svg(debug_out_path("support-intermediate-layers-raw-%d-%lf.svg", iRun, layer_intermediate.print_z), bbox);
                    svg.draw(union_ex(polygons_new),                    "blue", 0.5f);
                    svg.draw(to_polylines(polygons_new),                "blue");
                    svg.draw(union_safety_offset_ex(polygons_trimming), "red", 0.5f);
                    svg.draw(to_polylines(polygons_trimming),           "red");
                }
        #endif /* SLIC3R_DEBUG */

                // Trim the polygons, store them.
                if (polygons_trimming.empty())
                    layer_intermediate.polygons = std::move(polygons_new);
                else
                    layer_intermediate.polygons = diff(
                        polygons_new,
                        polygons_trimming,
                        ApplySafetyOffset::Yes); // safety offset to merge the touching source polygons
                layer_intermediate.layer_type = SupporLayerType::Base;

        #if 0
                    // coordf_t fillet_radius_scaled = scale_(m_object_config->support_base_pattern_spacing);
                    // Fillet the base polygons and trim them again with the top, interface and contact layers.
                    $base->{$i} = diff(
                        offset2(
                            $base->{$i}, 
                            $fillet_radius_scaled, 
                            -$fillet_radius_scaled,
                            # Use a geometric offsetting for filleting.
                            JT_ROUND,
                            0.2*$fillet_radius_scaled),
                        $trim_polygons,
                        false); // don't apply the safety offset.
                }
        #endif
            }
        });
    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::generate_base_layers() in parallel - end";

#ifdef SLIC3R_DEBUG
    for (SupportGeneratorLayersPtr::const_iterator it = intermediate_layers.begin(); it != intermediate_layers.end(); ++it)
        ::Slic3r::SVG::export_expolygons(
            debug_out_path("support-intermediate-layers-untrimmed-%d-%lf.svg", iRun, (*it)->print_z),
            union_ex((*it)->polygons));
    ++ iRun;
#endif /* SLIC3R_DEBUG */

    // Trim to the smaller of the base / interface gaps: the interfaces are carved out of these layers later.
    // generate() trims the base further once the interfaces are known, if its gap is the larger one.
    this->trim_support_layers_by_object(object, intermediate_layers, m_slicing_params.gap_support_object, m_slicing_params.gap_object_support, m_support_params.gap_xy_min(),
        0., this->interface_sharp_tail_gap());
    trim_support_layers_by_belt_floor(m_slicing_params, *m_print_config, object, intermediate_layers);
}

// Belt printer: trim support layer polygons by the belt floor plane.
// For each support layer, computes the belt floor half-plane at that layer's print_z
// and subtracts it from the support polygons. This follows the same diff() pattern
// as trim_support_layers_by_object() so that interface layers derived from trimmed
// intermediates automatically inherit the belt floor trimming.
static void trim_support_layers_by_belt_floor(
    const SlicingParameters          &slicing_params,
    const PrintConfig                &print_config,
    const PrintObject                &object,
    SupportGeneratorLayersPtr        &support_layers)
{
    BeltFloorContext ctx;
    if (!ctx.init(slicing_params, print_config))
        return;

    tbb::parallel_for(tbb::blocked_range<size_t>(0, support_layers.size()),
        [&](const tbb::blocked_range<size_t> &range) {
            for (size_t i = range.begin(); i < range.end(); ++i)
                if (support_layers[i])
                    support_layers[i]->polygons = diff(support_layers[i]->polygons,
                                                       ctx.surface_polygon(support_layers[i]->print_z));
        });
}

void PrintObjectSupportMaterial::trim_support_layers_by_object(
    const PrintObject   &object,
    SupportGeneratorLayersPtr         &support_layers,
    const coordf_t       gap_extra_above,
    const coordf_t       gap_extra_below,
    const coordf_t       gap_xy,
    const coordf_t       min_width_near_object,
    const SharpTailGap   sharp_tail_gap,
    const std::vector<Polygons> *held_below) const
{
    const float gap_xy_scaled = float(scale_(gap_xy));
    const float min_width_scaled = float(scale_(min_width_near_object));

    // Collect non-empty layers to be processed in parallel.
    // This is a good idea as pulling a thread from a thread pool for an empty task is expensive.
    SupportGeneratorLayersPtr nonempty_layers;
    nonempty_layers.reserve(support_layers.size());
    for (size_t idx_layer = 0; idx_layer < support_layers.size(); ++ idx_layer) {
        SupportGeneratorLayer *support_layer = support_layers[idx_layer];
        if (! support_layer->polygons.empty() && support_layer->print_z >= m_slicing_params.raft_contact_top_z + EPSILON) {
            // Non-empty support layer and not a raft layer.
            nonempty_layers.push_back(support_layer);
        }
    }

    // For all intermediate support layers:
    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::trim_support_layers_by_object() in parallel - start";
    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, nonempty_layers.size()),
        [this, &object, &nonempty_layers, gap_extra_above, gap_extra_below, gap_xy_scaled, min_width_scaled, sharp_tail_gap, held_below](const tbb::blocked_range<size_t>& range) {
            size_t idx_object_layer_overlapping = size_t(-1);
            for (size_t idx_layer = range.begin(); idx_layer < range.end(); ++ idx_layer) {
                SupportGeneratorLayer &support_layer = *nonempty_layers[idx_layer];
                // BOOST_LOG_TRIVIAL(trace) << "Support generator - trim_support_layers_by_object - trimmming non-empty layer " << idx_layer << " of " << nonempty_layers.size();
                assert(! support_layer.polygons.empty() && support_layer.print_z >= m_slicing_params.raft_contact_top_z + EPSILON);
                Polygons polygons_trimming = this->object_trimming_polygons(
                    object, support_layer, gap_extra_above, gap_extra_below, gap_xy_scaled, idx_object_layer_overlapping, sharp_tail_gap);

                // $layer->slices contains the full shape of layer, thus including
                // perimeter's width. $support contains the full shape of support
                // material, thus including the width of its foremost extrusion.
                // We leave a gap equal to a full extrusion width.
                support_layer.polygons = diff(support_layer.polygons, polygons_trimming);

                if (min_width_scaled > 0.f && ! support_layer.polygons.empty() && ! polygons_trimming.empty()) {
                    // Pieces narrower than min_width (thin slivers and necks the trim left between the object and the
                    // support outline) would print as thin, fragile towers. Drop the ones next to the object;
                    // thin support elsewhere is left as it was.
                    // Orca patch: except a piece holding up an overhang of the part (held_below, not the Normal support
                    // expansion margin): a thin column under an overhang, dropped where it runs beside a wall and kept
                    // where the wall steps back, would stand on nothing (drop_support_without_support_below()).
                    Polygons thin = diff(support_layer.polygons, opening(support_layer.polygons, 0.5f * min_width_scaled));
                    if (! thin.empty()) {
                        const Polygons near_object = offset(polygons_trimming, min_width_scaled + float(SCALED_EPSILON));
                        Polygons       held;
                        if (held_below != nullptr) {
                            BoundingBox bbox = get_extents(thin);
                            bbox.offset(scale_(1.));
                            held = ClipperUtils::clip_clipper_polygons_with_subject_bbox(
                                support_held_area(object, *held_below, support_layer.print_z), bbox);
                        }
                        const double   min_held = support_held_min_area * sqr(scale_(1.));
                        ExPolygons     drop;
                        for (ExPolygon &piece : union_ex(thin)) {
                            if (! intersection(near_object, piece).empty() &&
                                (held.empty() || area(intersection(held, piece)) < min_held))
                                drop.emplace_back(std::move(piece));
                        }
                        if (! drop.empty())
                            support_layer.polygons = diff(support_layer.polygons, drop);
                    }
                }
            }
        });
    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::trim_support_layers_by_object() in parallel - end";
}

static bool support_layer_overlaps_object_layer(const SupportGeneratorLayer &support_layer, const Layer &object_layer, coordf_t bridging_height = 0.)
{
    if (std::abs(support_layer.print_z - object_layer.print_z) < EPSILON)
        return true;

    coordf_t object_lh = bridging_height > EPSILON ? bridging_height : object_layer.height;
    if (support_layer.print_z < object_layer.print_z && support_layer.print_z > object_layer.print_z - object_lh)
        return true;

    if (support_layer.print_z > object_layer.print_z && support_layer.bottom_z < object_layer.print_z - EPSILON)
        return true;

    return false;
}

Polygons PrintObjectSupportMaterial::object_trimming_polygons(
    const PrintObject            &object,
    const SupportGeneratorLayer  &support_layer,
    const coordf_t                gap_extra_above,
    const coordf_t                gap_extra_below,
    const float                   gap_xy_scaled,
    size_t                       &idx_object_layer_overlapping,
    const SharpTailGap            sharp_tail_gap) const
{
    // Find the overlapping object layers including the extra above / below gap.
    coordf_t z_threshold = support_layer.bottom_print_z() - gap_extra_below + EPSILON;
    idx_object_layer_overlapping = Layer::idx_higher_or_equal(
        object.layers().begin(), object.layers().end(), idx_object_layer_overlapping,
        [z_threshold](const Layer *layer){ return layer->print_z >= z_threshold; });
    // Collect all the object layers intersecting with this layer.
    Polygons polygons_trimming;
    size_t i = idx_object_layer_overlapping;
    for (; i < object.layers().size(); ++ i) {
        const Layer &object_layer = *object.layers()[i];
        if (object_layer.bottom_z() > support_layer.print_z + gap_extra_above - EPSILON)
            break;

        bool is_overlap = support_layer_overlaps_object_layer(support_layer, object_layer);
        for (const ExPolygon& expoly : object_layer.lslices) {
            // BBS
            bool is_sharptail = !intersection_ex({ expoly }, object_layer.sharp_tails).empty();
            coordf_t trimming_offset = is_sharptail && is_overlap && sharp_tail_gap == SharpTailGap::AtLeast ? std::max<coordf_t>(gap_xy_scaled, scale_(sharp_tail_xy_gap)) :
                                       is_sharptail && is_overlap && sharp_tail_gap == SharpTailGap::Gap ? gap_xy_scaled :
                                       is_sharptail ? scale_(sharp_tail_xy_gap) :
                                       is_overlap ? gap_xy_scaled :
                                       scale_(no_overlap_xy_gap);
            polygons_append(polygons_trimming, offset({ expoly }, trimming_offset, SUPPORT_SURFACES_OFFSET_PARAMETERS));
        }
    }
    if (!m_slicing_params.zero_gap_interface_top && m_object_config->thick_bridges) {
        // Collect all bottom surfaces, which will be extruded with a bridging flow.
        for (; i < object.layers().size(); ++ i) {
            const Layer &object_layer = *object.layers()[i];
            bool some_region_overlaps = false;
            for (LayerRegion *region : object_layer.regions()) {
                coordf_t bridging_height = region->region().bridging_height_avg(*m_print_config);
                if (object_layer.print_z - bridging_height > support_layer.print_z + gap_extra_above - EPSILON)
                    break;
                some_region_overlaps = true;

                bool is_overlap = support_layer_overlaps_object_layer(support_layer, object_layer, bridging_height);
                coordf_t trimming_offset = is_overlap ? gap_xy_scaled : scale_(no_overlap_xy_gap);
                polygons_append(polygons_trimming,
                    offset(region->fill_surfaces.filter_by_type(stBottomBridge), trimming_offset, SUPPORT_SURFACES_OFFSET_PARAMETERS));
                if (region->region().config().detect_overhang_wall.value)
                    // Add bridging perimeters.
                    SupportMaterialInternal::collect_bridging_perimeter_areas(region->perimeters, gap_xy_scaled, polygons_trimming);
            }
            if (! some_region_overlaps)
                break;
        }
    }
    return polygons_trimming;
}

void PrintObjectSupportMaterial::taper_interface_layers_xy_gap(
    const PrintObject                 &object,
    const SupportGeneratorLayersPtr   &top_contacts,
    const SupportGeneratorLayersPtr   &bottom_contacts,
    const SupportGeneratorLayersPtr   &intermediate_layers,
    const SupportGeneratorLayersPtr   &base_interface_layers,
    SupportGeneratorLayersPtr         &interface_layers) const
{
    const coordf_t gap_interface = m_support_params.gap_xy_interface;
    const coordf_t gap_base      = m_support_params.gap_xy;
    // The interface layers were carved out of the base trimmed to the smaller of the two gaps.
    const coordf_t gap_done      = m_support_params.gap_xy_min();
    // Layers printed with the interface filament in one stack, contact included.
    const size_t   n_top         = m_support_params.has_top_contacts    ? m_support_params.num_top_interface_layers_only()    : 0;
    const size_t   n_bottom      = m_support_params.has_bottom_contacts ? m_support_params.num_bottom_interface_layers_only() : 0;
    if (interface_layers.empty() || std::abs(gap_base - gap_interface) < EPSILON || (n_top < 2 && n_bottom < 2))
        return;

    // Interface layers are a dense rectilinear fill with no sheath: line ends reach the region outline (FillRectilinear's
    // infill overlap), so trim by half a full width as well, so the edge of the extrusion, not its centre line, keeps the gap.
    const Flow    &flow       = m_support_params.support_material_interface_flow;
    const coordf_t edge_extra = 0.5 * flow.width();
    // How far generate_interface_layers() may grow an interface region past the contact footprint it was projected from
    // (closing by the minimum island radius, outward smoothing).
    const double min_density = std::max(0.05, std::min(m_support_params.top_interface_density, m_support_params.bottom_interface_density));
    const float  own_margin  = float(flow.scaled_spacing() * (2. * 1.5 + 1. / min_density)) + float(SCALED_EPSILON);
    const bool   snug        = m_support_params.support_style == smsSnug;
    const SharpTailGap sharp_tail_gap = this->interface_sharp_tail_gap();

    std::vector<coordf_t> intermediate_z;
    intermediate_z.reserve(intermediate_layers.size());
    for (const SupportGeneratorLayer *layer : intermediate_layers)
        intermediate_z.emplace_back(layer->print_z);
    std::sort(intermediate_z.begin(), intermediate_z.end());
    // Number of support layers with print_z in (z_low, z_high].
    auto layers_in = [&intermediate_z](coordf_t z_low, coordf_t z_high) -> size_t {
        auto lo = std::upper_bound(intermediate_z.begin(), intermediate_z.end(), z_low + EPSILON);
        auto hi = std::upper_bound(intermediate_z.begin(), intermediate_z.end(), z_high + EPSILON);
        return hi > lo ? size_t(hi - lo) : 0;
    };

    // Outline of each tapered layer before tapering (empty: layer not tapered).
    std::vector<Polygons> untapered(interface_layers.size());

    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::taper_interface_layers_xy_gap() in parallel - start";
    tbb::parallel_for(tbb::blocked_range<size_t>(0, interface_layers.size()),
        [&](const tbb::blocked_range<size_t> &range) {
            for (size_t idx_layer = range.begin(); idx_layer < range.end(); ++ idx_layer) {
                SupportGeneratorLayer *layer = interface_layers[idx_layer];
                if (layer == nullptr || layer->polygons.empty() || layer->print_z < m_slicing_params.raft_contact_top_z + EPSILON)
                    continue;
                // Footprints of the contacts this layer was projected from, keyed by k / n: k = layers from the contact
                // (the contact itself is 0), n = interface filament layers of that stack.
                std::map<double, Polygons> footprints;
                if (n_top > 1)
                    for (const SupportGeneratorLayer *contact : top_contacts)
                        if (std::abs(contact->print_z - layer->print_z) < EPSILON) {
                            // A top contact at this very height: this layer is also the contact for the object above it
                            // (a sloped overhang makes one on every layer, as wide as the outward step, often narrower
                            // than one interface line, so it prints nothing on its own). Interface next to it keeps
                            // the interface gap (k = 0), so it merges with that contact and reaches the wall.
                            polygons_append(footprints[0.],
                                snug && contact->overhang_polygons ? *contact->overhang_polygons : contact->polygons);
                        } else if (contact->bottom_z > layer->print_z - EPSILON) {
                            size_t k = 1 + layers_in(layer->print_z, contact->bottom_z);
                            if (k < n_top)
                                polygons_append(footprints[double(k) / double(n_top)],
                                    snug && contact->overhang_polygons ? *contact->overhang_polygons : contact->polygons);
                        }
                if (n_bottom > 1)
                    for (const SupportGeneratorLayer *contact : bottom_contacts)
                        if (contact->print_z < layer->bottom_z + EPSILON) {
                            size_t k = 1 + layers_in(contact->print_z, layer->bottom_z);
                            if (k < n_bottom)
                                polygons_append(footprints[double(k) / double(n_bottom)], contact->polygons);
                        }
                // Nothing to taper: no footprint, or only contacts at this layer's own height.
                if (footprints.empty() || footprints.rbegin()->first < EPSILON)
                    continue;
                untapered[idx_layer] = layer->polygons;

                size_t idx_object_layer = size_t(-1);
                auto trim_to = [&](Polygons &&polygons, double t) -> Polygons {
                    const coordf_t gap = gap_interface + (gap_base - gap_interface) * t;
                    if (polygons.empty() || gap < gap_done + EPSILON)
                        return std::move(polygons);
                    return diff(polygons, this->object_trimming_polygons(object, *layer,
                        m_slicing_params.gap_support_object, m_slicing_params.gap_object_support, float(scale_(gap + edge_extra)), idx_object_layer,
                        sharp_tail_gap));
                };
                // Each region takes the gap of the nearest contact it was projected from; what no footprint covers takes
                // the gap of the farthest one.
                Polygons remaining = std::move(layer->polygons);
                Polygons result;
                for (auto &[t, footprint] : footprints) {
                    Polygons own = intersection(remaining, offset(footprint, own_margin));
                    if (own.empty())
                        continue;
                    remaining = diff(remaining, own);
                    polygons_append(result, trim_to(std::move(own), t));
                }
                if (! remaining.empty())
                    polygons_append(result, trim_to(std::move(remaining), footprints.rbegin()->first));
                layer->polygons = union_(result);
            }
        });
    BOOST_LOG_TRIVIAL(debug) << "PrintObjectSupportMaterial::taper_interface_layers_xy_gap() in parallel - end";

    // Where a tapered layer has no printable support within reach below (e.g. a slot too narrow for the base at its gap),
    // its tapered part would print in mid-air, away from the walls it could bridge between, or not at all. There the
    // layer keeps its untapered outline (the interface gap, wall to wall, like stock Orca's interface), and so does every
    // tapered layer above it in the stack. Bottom up, so each layer is checked against the final outline of the layer below.
    // Support narrower than about two extrusion widths prints little or nothing (a sparse base region that narrow gets
    // no fill line, e.g. the base left in a slot barely wider than twice the base gap): it is nothing to rest on.
    const float rest_open  = float(std::max(m_support_params.support_material_flow.scaled_width(), flow.scaled_width()));
    // Reach of support below: the taper overhangs the support under it by up to the difference of the gaps.
    const float rest_reach = float(scale_(std::abs(gap_base - gap_interface))) + float(flow.scaled_width());
    std::vector<Polygons> restored(interface_layers.size());
    std::vector<size_t> order;
    for (size_t i = 0; i < interface_layers.size(); ++ i)
        if (! untapered[i].empty())
            order.emplace_back(i);
    std::sort(order.begin(), order.end(), [&interface_layers](size_t a, size_t b) { return interface_layers[a]->print_z < interface_layers[b]->print_z; });
    for (size_t idx_layer : order) {
        SupportGeneratorLayer *layer = interface_layers[idx_layer];
        Polygons below;
        const SupportGeneratorLayersPtr *all_layers[] = { &intermediate_layers, &base_interface_layers, &interface_layers, &top_contacts, &bottom_contacts };
        for (const SupportGeneratorLayersPtr *layers : all_layers)
            for (const SupportGeneratorLayer *other : *layers)
                if (other != nullptr && other != layer && std::abs(other->print_z - layer->bottom_z) < EPSILON)
                    polygons_append(below, other->polygons);
        Polygons restored_below;
        for (size_t idx_other : order)
            if (idx_other != idx_layer && std::abs(interface_layers[idx_other]->print_z - layer->bottom_z) < EPSILON)
                polygons_append(restored_below, restored[idx_other]);
        // The untapered outline may run across the object (slots model: one region over a roof's five walls): cut the
        // object out at the interface gap.
        size_t   idx_object_layer = size_t(-1);
        Polygons outline = diff(untapered[idx_layer], this->object_trimming_polygons(object, *layer,
            m_slicing_params.gap_support_object, m_slicing_params.gap_object_support, float(scale_(gap_interface)), idx_object_layer, sharp_tail_gap));
        Polygons restore = diff(outline, offset(opening(union_(below), rest_open), rest_reach));
        if (! restored_below.empty())
            polygons_append(restore, intersection(outline, offset(restored_below, float(flow.scaled_width()))));
        // Slivers along the reach boundary are not worth restoring.
        restore = opening(union_(restore), float(0.5 * flow.scaled_width()));
        if (! restore.empty()) {
            layer->polygons = union_(layer->polygons, restore);
            restored[idx_layer] = std::move(restore);
        }
    }
}

/*
void PrintObjectSupportMaterial::clip_by_pillars(
    const PrintObject   &object,
    LayersPtr           &bottom_contacts,
    LayersPtr           &top_contacts,
    LayersPtr           &intermediate_contacts);

{
    // this prevents supplying an empty point set to BoundingBox constructor
    if (top_contacts.empty())
        return;

    coord_t pillar_size    = scale_(PILLAR_SIZE);
    coord_t pillar_spacing = scale_(PILLAR_SPACING);
    
    // A regular grid of pillars, filling the 2D bounding box.
    Polygons grid;
    {
        // Rectangle with a side of 2.5x2.5mm.
        Polygon pillar;
        pillar.points.push_back(Point(0, 0));
        pillar.points.push_back(Point(pillar_size, 0));
        pillar.points.push_back(Point(pillar_size, pillar_size));
        pillar.points.push_back(Point(0, pillar_size));
        
        // 2D bounding box of the projection of all contact polygons.
        BoundingBox bbox;
        for (LayersPtr::const_iterator it = top_contacts.begin(); it != top_contacts.end(); ++ it)
            bbox.merge(get_extents((*it)->polygons));
        grid.reserve(size_t(ceil(bb.size()(0) / pillar_spacing)) * size_t(ceil(bb.size()(1) / pillar_spacing)));
        for (coord_t x = bb.min(0); x <= bb.max(0) - pillar_size; x += pillar_spacing) {
            for (coord_t y = bb.min(1); y <= bb.max(1) - pillar_size; y += pillar_spacing) {
                grid.push_back(pillar);
                for (size_t i = 0; i < pillar.points.size(); ++ i)
                    grid.back().points[i].translate(Point(x, y));
            }
        }
    }
    
    // add pillars to every layer
    for my $i (0..n_support_z) {
        $shape->[$i] = [ @$grid ];
    }
    
    // build capitals
    for my $i (0..n_support_z) {
        my $z = $support_z->[$i];
        
        my $capitals = intersection(
            $grid,
            $contact->{$z} // [],
        );
        
        // work on one pillar at time (if any) to prevent the capitals from being merged
        // but store the contact area supported by the capital because we need to make 
        // sure nothing is left
        my $contact_supported_by_capitals = [];
        foreach my $capital (@$capitals) {
            // enlarge capital tops
            $capital = offset([$capital], +($pillar_spacing - $pillar_size)/2);
            push @$contact_supported_by_capitals, @$capital;
            
            for (my $j = $i-1; $j >= 0; $j--) {
                my $jz = $support_z->[$j];
                $capital = offset($capital, -$self->interface_flow->scaled_width/2);
                last if !@$capitals;
                push @{ $shape->[$j] }, @$capital;
            }
        }
        
        // Capitals will not generally cover the whole contact area because there will be
        // remainders. For now we handle this situation by projecting such unsupported
        // areas to the ground, just like we would do with a normal support.
        my $contact_not_supported_by_capitals = diff(
            $contact->{$z} // [],
            $contact_supported_by_capitals,
        );
        if (@$contact_not_supported_by_capitals) {
            for (my $j = $i-1; $j >= 0; $j--) {
                push @{ $shape->[$j] }, @$contact_not_supported_by_capitals;
            }
        }
    }
}

sub clip_with_shape {
    my ($self, $support, $shape) = @_;
    
    foreach my $i (keys %$support) {
        // don't clip bottom layer with shape so that we 
        // can generate a continuous base flange 
        // also don't clip raft layers
        next if $i == 0;
        next if $i < $self->object_config->raft_layers;
        $support->{$i} = intersection(
            $support->{$i},
            $shape->[$i],
        );
    }
}
*/

} // namespace Slic3r
