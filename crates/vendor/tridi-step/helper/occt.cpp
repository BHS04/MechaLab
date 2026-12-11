// The STEP child's work through OpenCASCADE: read the file with its colors
// and assembly, then heal and mesh each part on a thread of its own, and hand
// it back at every place the assembly puts it. Reached from main.cpp
// through `tridi_step_tessellate`, the only symbol it exports.

#include <BRepBndLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Message_ProgressRange.hxx>
#include <Poly_Triangulation.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <StepData_StepModel.hxx>
#include <Interface_Static.hxx>
#include <XSControl_WorkSession.hxx>
#include <STEPControl_Reader.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Vec.hxx>
#include <TopLoc_Location.hxx>
#if OCC_VERSION_HEX >= 0x070900
#include <ShapeProcess_ShapeContext.hxx>
#include <XSAlgo_ShapeProcessor.hxx>
#endif

#include <Precision.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_map>
#include <vector>

namespace {

using Color = std::array<float, 3>;

// the color of a face the file gives none: negative, as no real color is
// (tridi-step's parent.rs reads it so)
constexpr Color NONE = {-1.0F, -1.0F, -1.0F};

// what tridi_step_tessellate returns
enum Status : int { OK = 0, NOT_STEP = 1, NO_SOLID = 2, WRITE = 3 };

using IdsFn = int (*)(void *, const uint64_t *, size_t);
using PartFn = int (*)(void *, uint64_t, const float *, size_t);

// A part to mesh once: its shape, its faces' own colors, and each place the
// assembly puts it with the color that instance gives it, if any.
struct Part {
    TopoDS_Shape shape;
    std::unordered_map<const TopoDS_TShape *, Color> faces;
    std::optional<Color> own;
    std::vector<std::pair<gp_Trsf, std::optional<Color>>> at;
};

std::optional<Color> color_of(const Handle(XCAFDoc_ColorTool) & tool, const TDF_Label &l) {
    Quantity_Color c;
    if (tool->GetColor(l, XCAFDoc_ColorSurf, c) || tool->GetColor(l, XCAFDoc_ColorGen, c)) {
        // OpenCASCADE keeps them linear; the file's values, which the viewer
        // takes, are sRGB
        double r, g, b;
        c.Values(r, g, b, Quantity_TOC_sRGB);
        return Color{float(r), float(g), float(b)};
    }
    return std::nullopt;
}

// The colors of a part's sub-shapes (a face, or a solid or shell for all its
// faces), by face.
void sub_colors(const Handle(XCAFDoc_ColorTool) & tool, const TDF_Label &part, Part &p) {
    for (TDF_ChildIterator it(part); it.More(); it.Next()) {
        const TDF_Label &sub = it.Value();
        auto c = color_of(tool, sub);
        if (!c) {
            continue;
        }
        TopoDS_Shape s = XCAFDoc_ShapeTool::GetShape(sub);
        for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
            // a face's own color wins over its solid's: labels come in no set order
            auto [slot, fresh] = p.faces.try_emplace(e.Current().TShape().get(), *c);
            if (!fresh && s.ShapeType() == TopAbs_FACE) {
                slot->second = *c;
            }
        }
    }
}

// Every part under `l`, with the place and instance color the path to it
// gives; each part once, in the order first met (the ids the parent asks
// for again: the same file gives the same order).
void walk(const TDF_Label &l, const gp_Trsf &at, std::optional<Color> tint,
          const Handle(XCAFDoc_ColorTool) & colors, std::vector<TDF_Label> &seen, std::vector<Part> &parts) {
    if (XCAFDoc_ShapeTool::IsAssembly(l)) {
        TDF_LabelSequence comps;
        XCAFDoc_ShapeTool::GetComponents(l, comps);
        for (const TDF_Label &c : comps) {
            TDF_Label ref;
            if (!XCAFDoc_ShapeTool::GetReferredShape(c, ref)) {
                continue;
            }
            auto inner = color_of(colors, c);
            walk(ref, at * XCAFDoc_ShapeTool::GetLocation(c).Transformation(), inner ? inner : tint, colors, seen,
                 parts);
        }
        return;
    }
    TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(l);
    if (shape.IsNull()) {
        return;
    }
    // ponytail: a linear search, a hashed map if an assembly has thousands of parts
    size_t at_part = std::find(seen.begin(), seen.end(), l) - seen.begin();
    if (at_part == seen.size()) {
        seen.push_back(l);
        Part p;
        p.shape = shape;
        p.own = color_of(colors, l);
        sub_colors(colors, l, p);
        parts.push_back(std::move(p));
    }
    parts[at_part].at.emplace_back(at, tint);
}

// What the healing did to the faces, for their colors: a face it replaced
// takes the color of the one it came from.
#if OCC_VERSION_HEX >= 0x070900
void follow(const Handle(ShapeProcess_ShapeContext) & ctx, Part &p) {
    if (ctx.IsNull()) {
        return;
    }
    std::unordered_map<const TopoDS_TShape *, Color> moved;
    for (TopTools_DataMapIteratorOfDataMapOfShapeShape it(ctx->Map()); it.More(); it.Next()) {
        auto c = p.faces.find(it.Key().TShape().get());
        if (c == p.faces.end()) {
            continue;
        }
        for (TopExp_Explorer e(it.Value(), TopAbs_FACE); e.More(); e.Next()) {
            moved.emplace(e.Current().TShape().get(), c->second);
        }
    }
    p.faces.merge(moved);
}
#endif

// A part's triangles in its own coordinates: position, normal, its face's
// color (or NONE), FLOATS per vertex; the instance colors come later.
struct Mesh {
    std::vector<float> v;
    // per triangle: has its face a color of its own
    std::vector<bool> own;
};

Mesh mesh(Part &p, bool coarse) {
    Bnd_Box box;
    BRepBndLib::Add(p.shape, box);
    double diag = box.IsVoid() ? 1.0 : std::sqrt(box.SquareExtent());
    // ponytail: shares of the part's size; a setting if a file needs another
    double deflection = std::max(diag * (coarse ? 0.005 : 0.001), Precision::Confusion());
    BRepMesh_IncrementalMesh(p.shape, deflection, Standard_False, coarse ? 0.8 : 0.4, Standard_False);
    Mesh m;
    for (TopExp_Explorer e(p.shape, TopAbs_FACE); e.More(); e.Next()) {
        const TopoDS_Face &face = TopoDS::Face(e.Current());
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull()) {
            continue;
        }
        // the surface's normals at the nodes, in the nodes' frame; the
        // triangle's own where the surface has none (an apex)
        TopLoc_Location at_surface;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, at_surface);
        std::vector<std::optional<gp_Dir>> normals(tri->NbNodes() + 1);
        if (tri->HasUVNodes() && !surface.IsNull()) {
            // the surface's frame is the face's less the nodes' own
            gp_Trsf to_nodes = loc.Transformation().Inverted().Multiplied(at_surface.Transformation());
            for (int k = 1; k <= tri->NbNodes(); k++) {
                gp_Pnt2d uv = tri->UVNode(k);
                GeomLProp_SLProps props(surface, uv.X(), uv.Y(), 1, Precision::Confusion());
                if (props.IsNormalDefined()) {
                    normals[k] = props.Normal().Transformed(to_nodes);
                }
            }
        }
        const gp_Trsf &t = loc.Transformation();
        bool reversed = face.Orientation() == TopAbs_REVERSED;
        auto c = p.faces.find(face.TShape().get());
        Color color = c != p.faces.end() ? c->second : NONE;
        for (int i = 1; i <= tri->NbTriangles(); i++) {
            int a, b, cc;
            tri->Triangle(i).Get(a, b, cc);
            if (reversed) {
                std::swap(b, cc);
            }
            gp_Vec ab(tri->Node(a), tri->Node(b)), ac(tri->Node(a), tri->Node(cc));
            gp_Vec cross = ab.Crossed(ac);
            // a degenerate triangle shows nothing, and has no normal
            if (cross.SquareMagnitude() <= 0.0) {
                continue;
            }
            for (int k : {a, b, cc}) {
                gp_Pnt q = tri->Node(k).Transformed(t);
                // the surface's points one way, the face may go the other;
                // the winding already goes the face's way
                const std::optional<gp_Dir> &on_surface = normals[k];
                gp_Dir n = on_surface ? (reversed ? on_surface->Reversed() : *on_surface) : gp_Dir(cross);
                n.Transform(t);
                m.v.insert(m.v.end(), {float(q.X()), float(q.Y()), float(q.Z()), float(n.X()), float(n.Y()),
                                       float(n.Z()), color[0], color[1], color[2]});
            }
            m.own.push_back(c != p.faces.end());
        }
    }
    return m;
}

constexpr size_t FLOATS = 9;

// The part's triangles at each of its places, with the color each vertex
// shows: its face's own, else the instance's, else the part's, else NONE.
std::vector<float> place(const Mesh &m, const Part &p) {
    std::vector<float> out;
    out.reserve(m.v.size() * p.at.size());
    for (const auto &[t, tint] : p.at) {
        std::optional<Color> fill = tint ? tint : p.own;
        for (size_t i = 0; i + FLOATS <= m.v.size(); i += FLOATS) {
            gp_Pnt q(m.v[i], m.v[i + 1], m.v[i + 2]);
            gp_Dir n(m.v[i + 3], m.v[i + 4], m.v[i + 5]);
            q.Transform(t);
            n.Transform(t);
            bool own = m.own[i / (3 * FLOATS)];
            Color c = own ? Color{m.v[i + 6], m.v[i + 7], m.v[i + 8]} : fill.value_or(NONE);
            out.insert(out.end(), {float(q.X()), float(q.Y()), float(q.Z()), float(n.X()), float(n.Y()),
                                   float(n.Z()), c[0], c[1], c[2]});
        }
    }
    return out;
}

// STEPControl_Reader keeps the default healing to itself
struct Healing : STEPControl_Reader {
#if OCC_VERSION_HEX >= 0x070900
    using STEPControl_Reader::GetDefaultShapeFixParameters;
    using STEPControl_Reader::GetDefaultShapeProcessFlags;
#endif
};

} // namespace

// `ids` first gets the parts to do: the file's, or those of them in `only`
// if it isn't empty; then `part` gets each one's id and triangles at every
// place the assembly uses it, from several threads at once, as soon as it's
// done (empty if it gave none). A nonzero return from either stops it.
extern "C" int tridi_step_tessellate(const char *path, int coarse, const uint64_t *only, size_t n_only, void *ctx,
                                     IdsFn ids, PartFn part) {
    std::vector<Part> parts;
    try {
        STEPCAFControl_Reader reader;
        reader.SetColorMode(true);
        reader.SetNameMode(true);
        reader.SetLayerMode(false);
        if (reader.ReadFile(path) != IFSelect_RetDone) {
            return NOT_STEP;
        }
#if OCC_VERSION_HEX >= 0x070900
        // the healing, the bulk of the reading, is done below a part at a
        // time on every core; before 7.9 the reader does it, on one. After
        // ReadFile, which sets them back, and on both readers
        reader.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
        reader.ChangeReader().SetShapeProcessFlags(ShapeProcess::OperationsFlags());
#endif
        Handle(TDocStd_Document) doc;
        XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", doc);
        if (!reader.Transfer(doc)) {
            return NO_SOLID;
        }
        Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        Handle(XCAFDoc_ColorTool) colors = XCAFDoc_DocumentTool::ColorTool(doc->Main());
        TDF_LabelSequence roots;
        shapes->GetFreeShapes(roots);
        std::vector<TDF_Label> seen;
        for (const TDF_Label &r : roots) {
            walk(r, XCAFDoc_ShapeTool::GetLocation(r).Transformation(), color_of(colors, r), colors, seen, parts);
        }
    } catch (...) {
        return NOT_STEP;
    }
    std::vector<uint64_t> todo;
    for (uint64_t id = 1; id <= parts.size(); id++) {
        if (n_only == 0 || std::find(only, only + n_only, id) != only + n_only) {
            todo.push_back(id);
        }
    }
    if (todo.empty()) {
        return NO_SOLID;
    }
    if (ids(ctx, todo.data(), todo.size()) != 0) {
        return WRITE;
    }
#if OCC_VERSION_HEX >= 0x070900
    Healing defaults;
    auto params = defaults.GetDefaultShapeFixParameters();
    auto flags = defaults.GetDefaultShapeProcessFlags();
#endif
    std::atomic<size_t> next{0};
    std::atomic<bool> any{false}, failed{false};
    auto work = [&] {
        for (size_t i; !failed && (i = next++) < todo.size();) {
            uint64_t id = todo[i];
            Part &p = parts[id - 1];
            std::vector<float> v;
            // a part OpenCASCADE throws on is lost, like one it can't mesh;
            // the other parts still come
            try {
#if OCC_VERSION_HEX >= 0x070900
                XSAlgo_ShapeProcessor healer(params);
                p.shape = healer.ProcessShape(p.shape, flags, Message_ProgressRange());
                follow(healer.GetContext(), p);
#endif
                v = place(mesh(p, coarse != 0), p);
            } catch (...) {
                v.clear();
            }
            any = any || !v.empty();
            if (part(ctx, id, v.data(), v.size()) != 0) {
                failed = true;
            }
        }
    };
    size_t n = std::min<size_t>(std::max(1U, std::thread::hardware_concurrency()), todo.size());
    std::vector<std::thread> threads;
    for (size_t k = 0; k < n; k++) {
        threads.emplace_back(work);
    }
    for (auto &t : threads) {
        t.join();
    }
    if (failed) {
        return WRITE;
    }
    return any ? OK : NO_SOLID;
}


// ---------------------- MechaLab XCAF hierarchy bridge ----------------------
// This path stays inside the same XCAF document as the STEP reader. Definition
// geometry is tessellated in definition-local coordinates; occurrences retain
// their independent parent path and local placement.

#include <XCAFDoc_LengthUnit.hxx>
#include <sstream>
#include <NCollection_Sequence.hxx>
#include <cctype>
#include <iomanip>
#include <string>
#include <set>
#include <cstring>
#include <cstdio>
#include <stdexcept>

namespace {

using ByteWriter = int (*)(void *, const void *, size_t);

struct XcafDefinitionRecord {
    TDF_Label label;
    std::string id;
    std::string name;
    bool assembly = false;
    std::string geometry_record_id;
};

struct XcafOccurrenceRecord {
    std::string id;
    std::string definition_id;
    std::string parent_id;
    std::string name;
    gp_Trsf local_transform;
    bool has_parent = false;
};

struct XcafGeometryRecord {
    std::string record_id;
    std::string definition_id;
    uint64_t vertex_count = 0;
    uint64_t index_count = 0;
    std::vector<uint8_t> bytes;
};

struct XcafFileUnit {
    std::string name;
    bool has_meters_per_unit = false;
    double meters_per_unit = 0.0;
};

bool step_length_unit_scale(const std::string &source_name, double &meters_per_unit) {
    std::string normalized;
    normalized.reserve(source_name.size());
    for (unsigned char character : source_name) {
        if (std::isalnum(character)) {
            normalized.push_back(static_cast<char>(std::tolower(character)));
        }
    }
    if (normalized == "mm" || normalized == "millimetre" || normalized == "millimeter") {
        meters_per_unit = 0.001;
    } else if (normalized == "cm" || normalized == "centimetre" || normalized == "centimeter") {
        meters_per_unit = 0.01;
    } else if (normalized == "dm" || normalized == "decimetre" || normalized == "decimeter") {
        meters_per_unit = 0.1;
    } else if (normalized == "m" || normalized == "metre" || normalized == "meter") {
        meters_per_unit = 1.0;
    } else if (normalized == "dam" || normalized == "decametre" || normalized == "decameter") {
        meters_per_unit = 10.0;
    } else if (normalized == "hm" || normalized == "hectometre" || normalized == "hectometer") {
        meters_per_unit = 100.0;
    } else if (normalized == "km" || normalized == "kilometre" || normalized == "kilometer") {
        meters_per_unit = 1000.0;
    } else if (normalized == "megametre" || normalized == "megameter") {
        meters_per_unit = 1.0e6;
    } else if (normalized == "gigametre" || normalized == "gigameter") {
        meters_per_unit = 1.0e9;
    } else if (normalized == "micron" || normalized == "micrometre" || normalized == "micrometer") {
        meters_per_unit = 1.0e-6;
    } else if (normalized == "nanometre" || normalized == "nanometer") {
        meters_per_unit = 1.0e-9;
    } else if (normalized == "picometre" || normalized == "picometer") {
        meters_per_unit = 1.0e-12;
    } else if (normalized == "femtometre" || normalized == "femtometer") {
        meters_per_unit = 1.0e-15;
    } else if (normalized == "attometre" || normalized == "attometer") {
        meters_per_unit = 1.0e-18;
    } else if (normalized == "inch" || normalized == "in") {
        meters_per_unit = 0.0254;
    } else if (normalized == "foot" || normalized == "feet" || normalized == "ft") {
        meters_per_unit = 0.3048;
    } else if (normalized == "mile" || normalized == "statmile") {
        meters_per_unit = 1609.344;
    } else if (normalized == "mil") {
        meters_per_unit = 2.54e-5;
    } else {
        return false;
    }
    return true;
}

struct XcafBuild {
    Handle(TDocStd_Document) document;
    Handle(XCAFDoc_ShapeTool) shapes;
    Handle(XCAFDoc_ColorTool) colors;
    std::vector<XcafDefinitionRecord> definitions;
    std::vector<XcafOccurrenceRecord> occurrences;
    std::vector<XcafGeometryRecord> geometry;
    std::unordered_map<std::string, size_t> definition_index;
    std::vector<std::string> diagnostics;
    size_t max_definitions = 100000;
    size_t max_occurrences = 1000000;
    size_t max_depth = 512;
    uint64_t total_mesh_payload_bytes = 0;
    uint64_t max_total_mesh_payload_bytes = 1024ULL * 1024ULL * 1024ULL;
};

std::string label_entry(const TDF_Label &label) {
    TCollection_AsciiString entry;
    TDF_Tool::Entry(label, entry);
    return entry.ToCString();
}

std::string label_name(const TDF_Label &label) {
    Handle(TDataStd_Name) attribute;
    if (label.FindAttribute(TDataStd_Name::GetID(), attribute)) {
        TCollection_AsciiString text(attribute->Get());
        if (!text.IsEmpty()) {
            return text.ToCString();
        }
    }
    return label_entry(label);
}

std::string definition_id(const TDF_Label &label) {
    return "definition:" + label_entry(label);
}

std::string json_escape(const std::string &value) {
    std::ostringstream out;
    for (unsigned char ch : value) {
        switch (ch) {
        case '"': out << "\\\""; break;
        case '\\': out << "\\\\"; break;
        case '\b': out << "\\b"; break;
        case '\f': out << "\\f"; break;
        case '\n': out << "\\n"; break;
        case '\r': out << "\\r"; break;
        case '\t': out << "\\t"; break;
        default:
            if (ch < 0x20) {
                const char hex[] = "0123456789abcdef";
                out << "\\u00" << hex[(ch >> 4) & 0x0f] << hex[ch & 0x0f];
            } else {
                out << static_cast<char>(ch);
            }
        }
    }
    return out.str();
}

size_t ensure_definition(XcafBuild &build, const TDF_Label &label) {
    const std::string id = definition_id(label);
    auto found = build.definition_index.find(id);
    if (found != build.definition_index.end()) {
        return found->second;
    }
    if (build.definitions.size() >= build.max_definitions) {
        throw std::runtime_error("STEP definition count exceeds configured limit");
    }
    XcafDefinitionRecord definition;
    definition.label = label;
    definition.id = id;
    definition.name = label_name(label);
    definition.assembly = XCAFDoc_ShapeTool::IsAssembly(label);
    const size_t index = build.definitions.size();
    build.definitions.push_back(std::move(definition));
    build.definition_index.emplace(id, index);
    return index;
}

void walk_xcaf_occurrence(
    XcafBuild &build,
    const TDF_Label &definition_label,
    const std::string &occurrence_id,
    const std::string &parent_id,
    bool has_parent,
    const gp_Trsf &local_transform,
    const std::string &occurrence_name,
    size_t depth,
    std::set<std::string> &active_definitions) {
    if (depth > build.max_depth) {
        throw std::runtime_error("STEP occurrence hierarchy exceeds configured depth");
    }
    if (build.occurrences.size() >= build.max_occurrences) {
        throw std::runtime_error("STEP occurrence count exceeds configured limit");
    }

    const size_t def_index = ensure_definition(build, definition_label);
    const std::string def_id = build.definitions[def_index].id;
    build.occurrences.push_back({
        occurrence_id,
        def_id,
        parent_id,
        occurrence_name,
        local_transform,
        has_parent,
    });

    if (!build.definitions[def_index].assembly) {
        return;
    }
    if (!active_definitions.insert(def_id).second) {
        throw std::runtime_error("cyclic STEP assembly definition reference");
    }

    TDF_LabelSequence components;
    XCAFDoc_ShapeTool::GetComponents(definition_label, components);
    for (const TDF_Label &component_label : components) {
        TDF_Label referred_definition;
        if (!XCAFDoc_ShapeTool::GetReferredShape(component_label, referred_definition)) {
            build.diagnostics.push_back("component_reference_unresolved:" + label_entry(component_label));
            continue;
        }
        const std::string child_id = occurrence_id + "/" + label_entry(component_label);
        walk_xcaf_occurrence(
            build,
            referred_definition,
            child_id,
            occurrence_id,
            true,
            XCAFDoc_ShapeTool::GetLocation(component_label).Transformation(),
            label_name(component_label),
            depth + 1,
            active_definitions);
    }
    active_definitions.erase(def_id);
}

void append_u32_le(std::vector<uint8_t> &bytes, uint32_t value) {
    for (unsigned shift = 0; shift < 32; shift += 8) {
        bytes.push_back(static_cast<uint8_t>((value >> shift) & 0xffU));
    }
}

void append_u64_le(std::vector<uint8_t> &bytes, uint64_t value) {
    for (unsigned shift = 0; shift < 64; shift += 8) {
        bytes.push_back(static_cast<uint8_t>((value >> shift) & 0xffULL));
    }
}

void append_f32_le(std::vector<uint8_t> &bytes, float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    append_u32_le(bytes, bits);
}

std::vector<uint8_t> make_mesh_payload(const Mesh &mesh_data, uint64_t &vertices, uint64_t &indices) {
    if (mesh_data.v.empty() || mesh_data.v.size() % FLOATS != 0) {
        return {};
    }
    vertices = static_cast<uint64_t>(mesh_data.v.size() / FLOATS);
    indices = vertices;
    if (vertices == 0 || vertices > 20000000 || indices % 3 != 0 || indices > 60000000) {
        throw std::runtime_error("STEP definition tessellation exceeds mesh limits");
    }
    std::vector<uint8_t> bytes;
    const uint64_t payload_bytes = 24ULL + vertices * 12ULL + indices * 4ULL;
    if (payload_bytes > 512ULL * 1024ULL * 1024ULL) {
        throw std::runtime_error("STEP definition mesh exceeds payload limit");
    }
    bytes.reserve(static_cast<size_t>(payload_bytes));
    const char magic[] = "MLMESH01";
    bytes.insert(bytes.end(), magic, magic + 8);
    append_u64_le(bytes, vertices);
    append_u64_le(bytes, indices);
    for (size_t i = 0; i < mesh_data.v.size(); i += FLOATS) {
        for (size_t axis = 0; axis < 3; ++axis) {
            const float value = mesh_data.v[i + axis];
            if (!std::isfinite(value)) {
                throw std::runtime_error("STEP mesh contains a non-finite vertex");
            }
            append_f32_le(bytes, value);
        }
    }
    for (uint64_t index = 0; index < indices; ++index) {
        append_u32_le(bytes, static_cast<uint32_t>(index));
    }
    return bytes;
}

void tessellate_definitions(XcafBuild &build) {
    Healing defaults;
#if OCC_VERSION_HEX >= 0x070900
    auto params = defaults.GetDefaultShapeFixParameters();
    auto flags = defaults.GetDefaultShapeProcessFlags();
#endif
    for (auto &definition : build.definitions) {
        if (definition.assembly) {
            continue;
        }
        TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(definition.label);
        if (shape.IsNull()) {
            build.diagnostics.push_back("definition_has_no_shape:" + definition.id);
            continue;
        }
        Part part;
        part.shape = shape;
        part.own = color_of(build.colors, definition.label);
        sub_colors(build.colors, definition.label, part);
        try {
#if OCC_VERSION_HEX >= 0x070900
            XSAlgo_ShapeProcessor healer(params);
            part.shape = healer.ProcessShape(part.shape, flags, Message_ProgressRange());
            follow(healer.GetContext(), part);
#endif
            Mesh mesh_data = mesh(part, false);
            uint64_t vertex_count = 0;
            uint64_t index_count = 0;
            auto payload = make_mesh_payload(mesh_data, vertex_count, index_count);
            if (payload.empty()) {
                build.diagnostics.push_back("definition_tessellation_empty:" + definition.id);
                continue;
            }
            const uint64_t payload_size = static_cast<uint64_t>(payload.size());
            if (payload_size > build.max_total_mesh_payload_bytes
                || build.total_mesh_payload_bytes > build.max_total_mesh_payload_bytes - payload_size) {
                throw std::runtime_error("STEP aggregate mesh output exceeds configured limit");
            }
            build.total_mesh_payload_bytes += payload_size;
            XcafGeometryRecord record;
            record.record_id = "mesh:" + definition.id;
            record.definition_id = definition.id;
            record.vertex_count = vertex_count;
            record.index_count = index_count;
            record.bytes = std::move(payload);
            definition.geometry_record_id = record.record_id;
            build.geometry.push_back(std::move(record));
        } catch (const Standard_Failure &failure) {
            build.diagnostics.push_back("definition_tessellation_failed:" + definition.id + ":" + failure.GetMessageString());
        }
    }
}

std::array<double, 16> matrix_values(const gp_Trsf &transform) {
    return {
        transform.Value(1, 1), transform.Value(1, 2), transform.Value(1, 3), transform.Value(1, 4),
        transform.Value(2, 1), transform.Value(2, 2), transform.Value(2, 3), transform.Value(2, 4),
        transform.Value(3, 1), transform.Value(3, 2), transform.Value(3, 3), transform.Value(3, 4),
        0.0, 0.0, 0.0, 1.0
    };
}

std::string build_manifest(
    const XcafBuild &build,
    const std::string &source_sha256,
    bool has_document_length_unit,
    double document_meters_per_unit,
    const std::vector<XcafFileUnit> &file_length_units) {
    std::ostringstream json;
    json << std::setprecision(17);
    json << "{";
    json << "\"protocol_version\":1,";
    json << "\"source_document_sha256\":\"" << json_escape(source_sha256) << "\",";
    json << "\"backend\":{\"occt_version\":\""
         << OCC_VERSION_MAJOR << "." << OCC_VERSION_MINOR << "." << OCC_VERSION_MAINTENANCE
         << "\",\"helper_version\":\"mechalab-xcaf-1\"},";
    json << "\"step_schema\":null,";
    json << "\"file_length_units\":[";
    for (size_t i = 0; i < file_length_units.size(); ++i) {
        if (i) json << ",";
        const auto &unit = file_length_units[i];
        json << "{\"name\":\"" << json_escape(unit.name) << "\",\"meters_per_unit\":";
        if (unit.has_meters_per_unit) json << unit.meters_per_unit;
        else json << "null";
        json << "}";
    }
    json << "],";
    json << "\"document_length_unit\":\""
         << (has_document_length_unit ? "occt_document_unit" : "unknown") << "\",";
    json << "\"document_meters_per_unit\":";
    if (has_document_length_unit) json << document_meters_per_unit;
    else json << "null";
    json << ",";
    json << "\"coordinate_convention\":\"occt_right_handed_xyz\",";
    json << "\"definitions\":[";
    for (size_t i = 0; i < build.definitions.size(); ++i) {
        if (i) json << ",";
        const auto &definition = build.definitions[i];
        json << "{";
        json << "\"source_id\":\"" << json_escape(definition.id) << "\",";
        json << "\"name\":\"" << json_escape(definition.name) << "\",";
        json << "\"kind\":\"" << (definition.assembly ? "assembly" : "part") << "\",";
        json << "\"geometry_record_id\":";
        if (definition.geometry_record_id.empty()) json << "null";
        else json << "\"" << json_escape(definition.geometry_record_id) << "\"";
        json << ",\"appearance_status\":\"not_supported\",";
        json << "\"source_label\":\"" << json_escape(label_entry(definition.label)) << "\"";
        json << "}";
    }
    json << "],";
    json << "\"occurrences\":[";
    for (size_t i = 0; i < build.occurrences.size(); ++i) {
        if (i) json << ",";
        const auto &occurrence = build.occurrences[i];
        const auto matrix = matrix_values(occurrence.local_transform);
        json << "{";
        json << "\"source_id\":\"" << json_escape(occurrence.id) << "\",";
        json << "\"definition_id\":\"" << json_escape(occurrence.definition_id) << "\",";
        json << "\"parent_occurrence_id\":";
        if (occurrence.has_parent) json << "\"" << json_escape(occurrence.parent_id) << "\"";
        else json << "null";
        json << ",\"name\":\"" << json_escape(occurrence.name) << "\",";
        json << "\"transform_local_to_parent\":[";
        for (size_t row = 0; row < 4; ++row) {
            if (row) json << ",";
            json << "[";
            for (size_t col = 0; col < 4; ++col) {
                if (col) json << ",";
                json << matrix[row * 4 + col];
            }
            json << "]";
        }
        json << "],\"placement_status\":\"resolved\"}";
    }
    json << "],";
    json << "\"diagnostics\":[";
    bool first = true;
    if (!has_document_length_unit) {
        json << "{\"code\":\"document_length_unit_not_available\",\"message\":\"Open CASCADE did not expose its transferred document length scale; an explicit user unit selection remains required.\"}";
        first = false;
    }
    if (file_length_units.empty()) {
        if (!first) json << ",";
        json << "{\"code\":\"file_length_units_not_available\",\"message\":\"The STEP reader did not expose any source representation length units.\"}";
        first = false;
    }
    if (!build.geometry.empty()) {
        if (!first) json << ",";
        json << "{\"code\":\"appearance_not_retained\",\"message\":\"The first XCAF bridge mesh payload does not preserve face or instance colors.\"}";
        first = false;
    }
    for (const auto &diagnostic : build.diagnostics) {
        if (!first) json << ",";
        json << "{\"code\":\"adapter_diagnostic\",\"message\":\"" << json_escape(diagnostic) << "\"}";
        first = false;
    }
    json << "],";
    json << "\"geometry_records\":[";
    for (size_t i = 0; i < build.geometry.size(); ++i) {
        if (i) json << ",";
        const auto &record = build.geometry[i];
        json << "{";
        json << "\"record_id\":\"" << json_escape(record.record_id) << "\",";
        json << "\"definition_id\":\"" << json_escape(record.definition_id) << "\",";
        json << "\"mesh_encoding\":\"MLMESH01\",";
        json << "\"vertex_count\":" << record.vertex_count << ",";
        json << "\"index_count\":" << record.index_count << ",";
        json << "\"payload_byte_length\":" << record.bytes.size();
        json << "}";
    }
    json << "]";
    json << "}";
    return json.str();
}

int write_all(void *context, ByteWriter writer, const void *data, size_t length) {
    return writer(context, data, length) == 0 ? 0 : 1;
}

int write_u32(void *context, ByteWriter writer, uint32_t value) {
    uint8_t bytes[4] = {
        static_cast<uint8_t>(value & 0xffU),
        static_cast<uint8_t>((value >> 8) & 0xffU),
        static_cast<uint8_t>((value >> 16) & 0xffU),
        static_cast<uint8_t>((value >> 24) & 0xffU)
    };
    return write_all(context, writer, bytes, sizeof(bytes));
}

int write_u64(void *context, ByteWriter writer, uint64_t value) {
    uint8_t bytes[8];
    for (unsigned shift = 0; shift < 64; shift += 8) {
        bytes[shift / 8] = static_cast<uint8_t>((value >> shift) & 0xffULL);
    }
    return write_all(context, writer, bytes, sizeof(bytes));
}

} // namespace

extern "C" int tridi_step_xcaf_bundle(
    const char *path,
    const char *source_sha256,
    void *context,
    ByteWriter writer) {
    if (path == nullptr || source_sha256 == nullptr || writer == nullptr) {
        return WRITE;
    }

    XcafBuild build;
    bool has_document_length_unit = false;
    double document_meters_per_unit = 1.0;
    std::vector<XcafFileUnit> file_length_units;
    try {
        STEPCAFControl_Reader reader;
        reader.SetColorMode(true);
        reader.SetNameMode(true);
        reader.SetLayerMode(false);
        if (reader.ReadFile(path) != IFSelect_RetDone) {
            return NOT_STEP;
        }

        // The STEP reader's units are the source-file units. They are not
        // necessarily the same as the internal unit chosen for the XCAF
        // document during transfer.
        NCollection_Sequence<TCollection_AsciiString> length_names;
        NCollection_Sequence<TCollection_AsciiString> angle_names;
        NCollection_Sequence<TCollection_AsciiString> solid_angle_names;
        reader.ChangeReader().FileUnits(length_names, angle_names, solid_angle_names);
        for (int index = 1; index <= length_names.Length(); ++index) {
            XcafFileUnit unit;
            unit.name = length_names.Value(index).ToCString();
            unit.has_meters_per_unit =
                step_length_unit_scale(unit.name, unit.meters_per_unit);
            file_length_units.push_back(std::move(unit));
        }
#if OCC_VERSION_HEX >= 0x070900
        reader.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
        reader.ChangeReader().SetShapeProcessFlags(ShapeProcess::OperationsFlags());
#endif
        XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", build.document);
        if (!reader.Transfer(build.document)) {
            return NO_SOLID;
        }
        build.shapes = XCAFDoc_DocumentTool::ShapeTool(build.document->Main());
        build.colors = XCAFDoc_DocumentTool::ColorTool(build.document->Main());
        has_document_length_unit =
            XCAFDoc_DocumentTool::GetLengthUnit(build.document, document_meters_per_unit);
        TDF_LabelSequence roots;
        build.shapes->GetFreeShapes(roots);
        if (roots.IsEmpty()) {
            return NO_SOLID;
        }
        std::set<std::string> active_definitions;
        for (const TDF_Label &root : roots) {
            const std::string root_occurrence_id = "occurrence:" + label_entry(root);
            walk_xcaf_occurrence(
                build,
                root,
                root_occurrence_id,
                "",
                false,
                XCAFDoc_ShapeTool::GetLocation(root).Transformation(),
                label_name(root),
                0,
                active_definitions);
        }
        tessellate_definitions(build);
    } catch (const Standard_Failure &failure) {
        std::fprintf(stderr, "STEP/XCAF transfer failed: %s\n", failure.GetMessageString());
        return NOT_STEP;
    } catch (const std::exception &failure) {
        std::fprintf(stderr, "STEP/XCAF bridge failed: %s\n", failure.what());
        return NO_SOLID;
    } catch (...) {
        std::fprintf(stderr, "STEP/XCAF bridge failed with an unknown error\n");
        return NO_SOLID;
    }

    if (build.geometry.empty()) {
        return NO_SOLID;
    }
    const std::string manifest = build_manifest(
        build,
        source_sha256,
        has_document_length_unit,
        document_meters_per_unit,
        file_length_units);
    if (manifest.size() > 64ULL * 1024ULL * 1024ULL) {
        return NO_SOLID;
    }
    const char magic[] = "MLXCAF01";
    if (write_all(context, writer, magic, 8)
        || write_u32(context, writer, 1)
        || write_u64(context, writer, static_cast<uint64_t>(manifest.size()))
        || write_all(context, writer, manifest.data(), manifest.size())
        || write_u32(context, writer, static_cast<uint32_t>(build.geometry.size()))) {
        return WRITE;
    }
    uint64_t total_bytes = static_cast<uint64_t>(manifest.size());
    for (const auto &record : build.geometry) {
        if (record.record_id.empty() || record.record_id.size() > 4096
            || record.bytes.size() > 512ULL * 1024ULL * 1024ULL) {
            return NO_SOLID;
        }
        total_bytes += static_cast<uint64_t>(record.record_id.size() + record.bytes.size());
        if (total_bytes > 1024ULL * 1024ULL * 1024ULL) {
            return NO_SOLID;
        }
        if (write_u32(context, writer, static_cast<uint32_t>(record.record_id.size()))
            || write_all(context, writer, record.record_id.data(), record.record_id.size())
            || write_u64(context, writer, static_cast<uint64_t>(record.bytes.size()))
            || write_all(context, writer, record.bytes.data(), record.bytes.size())) {
            return WRITE;
        }
    }
    return OK;
}


constexpr int XCAF_FIXTURE_USAGE = 64;

// Interface_Static is process-global in OCCT 7.9. Serialize test-fixture
// writers so parallel unit tests cannot cross-contaminate output-unit settings.
static std::mutex xcaf_fixture_writer_mutex;

// Test-only fixture generator. It deliberately writes a real STEP/XCAF
// assembly: one root assembly instantiates the same subassembly twice; that
// subassembly contains one multi-solid part definition. A second free part
// provides an independent root shape for multiple-root coverage.
extern "C" int tridi_step_write_xcaf_test_fixture(const char *path, double meters_per_unit) {
    const std::lock_guard<std::mutex> fixture_writer_lock(xcaf_fixture_writer_mutex);
    if (path == nullptr || *path == '\0' || !std::isfinite(meters_per_unit)
        || meters_per_unit <= 0.0) {
        return XCAF_FIXTURE_USAGE;
    }
    try {
        Handle(TDocStd_Document) document;
        XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
        XCAFDoc_DocumentTool::SetLengthUnit(document, meters_per_unit);
        Handle(XCAFDoc_ShapeTool) shapes =
            XCAFDoc_DocumentTool::ShapeTool(document->Main());

        TopoDS_Compound gear_shape;
        BRep_Builder builder;
        builder.MakeCompound(gear_shape);
        builder.Add(gear_shape, BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
        builder.Add(
            gear_shape,
            BRepPrimAPI_MakeBox(gp_Pnt(20.0, 0.0, 0.0), 10.0, 10.0, 10.0).Shape());

        TDF_Label gear_definition =
            shapes->AddShape(gear_shape, Standard_False, Standard_False);
        TDataStd_Name::Set(gear_definition, TCollection_ExtendedString("Two-solid gear"));

        TDF_Label gearbox_definition = shapes->NewShape();
        TDataStd_Name::Set(
            gearbox_definition,
            TCollection_ExtendedString("Reusable gearbox"));
        gp_Trsf gear_local;
        gear_local.SetTranslation(gp_Vec(10.0, 0.0, 0.0));
        TDF_Label gear_component = shapes->AddComponent(
            gearbox_definition, gear_definition, TopLoc_Location(gear_local));
        TDataStd_Name::Set(
            gear_component,
            TCollection_ExtendedString("Gear instance"));

        TDF_Label machine_definition = shapes->NewShape();
        TDataStd_Name::Set(
            machine_definition,
            TCollection_ExtendedString("Machine root"));
        gp_Trsf gearbox_a;
        gearbox_a.SetTranslation(gp_Vec(100.0, 0.0, 0.0));
        TDF_Label gearbox_component_a = shapes->AddComponent(
            machine_definition, gearbox_definition, TopLoc_Location(gearbox_a));
        TDataStd_Name::Set(
            gearbox_component_a,
            TCollection_ExtendedString("Gearbox A"));

        gp_Trsf gearbox_b;
        gearbox_b.SetTranslation(gp_Vec(0.0, 200.0, 0.0));
        TDF_Label gearbox_component_b = shapes->AddComponent(
            machine_definition, gearbox_definition, TopLoc_Location(gearbox_b));
        TDataStd_Name::Set(
            gearbox_component_b,
            TCollection_ExtendedString("Gearbox B"));

        TDF_Label loose_definition = shapes->AddShape(
            BRepPrimAPI_MakeBox(5.0, 5.0, 5.0).Shape(),
            Standard_False,
            Standard_False);
        TDataStd_Name::Set(
            loose_definition,
            TCollection_ExtendedString("Independent root part"));

        shapes->UpdateAssemblies();

        // STEPControl's model constructor reads write.step.unit from the
        // Interface_Static registry. Configure it before constructing the
        // writer; setting StepData_StepModel afterwards does not reliably
        // update the unit entities emitted by the STEP header writer.
        const char *write_unit = nullptr;
        if (std::abs(meters_per_unit - 0.01) < 1.0e-12) {
            write_unit = "CM";
        } else if (std::abs(meters_per_unit - 0.001) < 1.0e-12) {
            write_unit = "MM";
        } else if (std::abs(meters_per_unit - 1.0) < 1.0e-12) {
            write_unit = "M";
        } else {
            std::fprintf(stderr, "unsupported STEP fixture unit scale\n");
            return XCAF_FIXTURE_USAGE;
        }
        if (!Interface_Static::SetCVal("write.step.unit", write_unit)) {
            std::fprintf(stderr, "could not configure STEP fixture output unit\n");
            return WRITE;
        }

        STEPCAFControl_Writer writer;
        writer.SetNameMode(Standard_True);
        writer.SetColorMode(Standard_True);
        if (!writer.Transfer(document, STEPControl_AsIs)) {
            std::fprintf(stderr, "could not transfer generated STEP/XCAF fixture\n");
            return WRITE;
        }

        // Transfer creates/replaces the writer model. Set its write unit only
        // after that operation; setting the pre-transfer model is discarded.
        // StepData_StepModel expresses this scale as millimetres per STEP unit:
        // 10 mm/unit is a centimeter file, 1 mm/unit is a millimeter file.
        Handle(StepData_StepModel) step_model =
            Handle(StepData_StepModel)::DownCast(writer.ChangeWriter().WS()->Model());
        if (step_model.IsNull()) {
            std::fprintf(stderr, "could not access transferred STEP model\n");
            return WRITE;
        }
        step_model->SetWriteLengthUnit(meters_per_unit * 1000.0);
        if (writer.Write(path) != IFSelect_RetDone) {
            std::fprintf(stderr, "could not write generated STEP/XCAF fixture\n");
            return WRITE;
        }
        return OK;
    } catch (const Standard_Failure &failure) {
        std::fprintf(
            stderr,
            "STEP/XCAF fixture generation failed: %s\n",
            failure.GetMessageString());
        return NO_SOLID;
    } catch (const std::exception &failure) {
        std::fprintf(stderr, "STEP/XCAF fixture generation failed: %s\n", failure.what());
        return NO_SOLID;
    } catch (...) {
        std::fprintf(stderr, "STEP/XCAF fixture generation failed with an unknown error\n");
        return NO_SOLID;
    }
}
