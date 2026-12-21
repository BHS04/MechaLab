#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools.hxx>
#include <GProp_GProps.hxx>
#include <gp_Pln.hxx>
#include <BRepBndLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <STEPCAFControl_Controller.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESData_GlobalSection.hxx>
#include <IGESData_IGESModel.hxx>
#include <Standard_Version.hxx>
#include <Standard_Failure.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TColStd_SequenceOfAsciiString.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDataStd_Name.hxx>
#include <gp_Ax1.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <TDF_Tool.hxx>
#include <TDocStd_Document.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <UnitsMethods.hxx>
#include <UnitsMethods_LengthUnit.hxx>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <memory>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <openssl/evp.h>
#include <unistd.h>

namespace {

constexpr std::uint32_t PROTOCOL_VERSION = 4;
constexpr std::size_t MAX_MANIFEST_BYTES = 32U * 1024U * 1024U;
constexpr std::size_t MAX_DEFINITIONS = 50'000;
constexpr std::size_t MAX_OCCURRENCES = 250'000;
constexpr std::size_t MAX_HIERARCHY_DEPTH = 512;
constexpr std::size_t MAX_GEOMETRY_RECORDS = 50'000;
constexpr std::size_t MAX_CYLINDRICAL_FEATURES = 50'000;
constexpr std::size_t MAX_CYLINDRICAL_FEATURES_PER_DEFINITION = 4'096;
constexpr std::size_t MAX_FACE_APPEARANCES = 100'000;
constexpr std::size_t MAX_FACE_APPEARANCES_PER_DEFINITION = 4'096;
constexpr std::size_t MAX_RECORD_ID_BYTES = 4096;
constexpr std::size_t MAX_MESH_RECORD_BYTES = 128U * 1024U * 1024U;
constexpr std::size_t MAX_TOTAL_PAYLOAD_BYTES = 512U * 1024U * 1024U;
constexpr std::uint64_t MAX_SOURCE_FILE_BYTES = 512ULL * 1024ULL * 1024ULL;
constexpr std::size_t MAX_VERTICES_PER_MESH = (MAX_MESH_RECORD_BYTES - 24U) / 16U;
constexpr const char* MESH_MAGIC = "MLMESH01";

struct FileUnit {
    std::string name;
    double meters_per_unit = 0.0;
};

struct CylindricalFeature {
    std::string source_id;
    std::array<double, 3> axis_origin{};
    std::array<double, 3> axis_direction{};
    double radius = 0.0;
    std::array<double, 2> axial_extent{};
};

struct Definition {
    std::string source_id;
    std::string name;
    std::string kind;
    std::string source_label;
    std::optional<std::string> geometry_record_id;
    std::optional<std::array<float, 4>> surface_color_rgba_srgb;
    std::vector<CylindricalFeature> cylindrical_features;
};

struct Occurrence {
    std::string source_id;
    std::string definition_id;
    std::optional<std::string> parent_occurrence_id;
    std::string name;
    gp_Trsf local_to_parent;
};

struct FaceAppearance {
    std::string source_id;
    std::uint64_t first_index = 0;
    std::uint64_t index_count = 0;
    std::array<float, 4> base_color_srgba{};
};

struct GeometryRecord {
    std::string record_id;
    std::string definition_id;
    std::uint64_t vertex_count = 0;
    std::uint64_t index_count = 0;
    std::vector<std::uint8_t> payload;
    std::vector<FaceAppearance> face_appearances;
};

struct BuildState {
    Handle(XCAFDoc_ColorTool) color_tool;
    std::vector<Definition> definitions;
    std::vector<Occurrence> occurrences;
    std::vector<GeometryRecord> geometry;
    std::vector<std::string> diagnostics;
    std::unordered_map<std::string, std::size_t> definitions_by_label;
    std::unordered_set<std::string> active_assembly_path;
    std::size_t total_mesh_bytes = 0;
    std::size_t total_cylindrical_features = 0;
    std::size_t total_face_appearances = 0;
};

std::string label_entry(const TDF_Label& label) {
    TCollection_AsciiString entry;
    TDF_Tool::Entry(label, entry);
    return entry.ToCString();
}

void append_utf8(std::string& output, std::uint32_t code_point) {
    if (code_point <= 0x7fU) {
        output.push_back(static_cast<char>(code_point));
    } else if (code_point <= 0x7ffU) {
        output.push_back(static_cast<char>(0xc0U | (code_point >> 6U)));
        output.push_back(static_cast<char>(0x80U | (code_point & 0x3fU)));
    } else if (code_point <= 0xffffU) {
        output.push_back(static_cast<char>(0xe0U | (code_point >> 12U)));
        output.push_back(static_cast<char>(0x80U | ((code_point >> 6U) & 0x3fU)));
        output.push_back(static_cast<char>(0x80U | (code_point & 0x3fU)));
    } else {
        output.push_back(static_cast<char>(0xf0U | (code_point >> 18U)));
        output.push_back(static_cast<char>(0x80U | ((code_point >> 12U) & 0x3fU)));
        output.push_back(static_cast<char>(0x80U | ((code_point >> 6U) & 0x3fU)));
        output.push_back(static_cast<char>(0x80U | (code_point & 0x3fU)));
    }
}

std::string extended_string_to_utf8(const TCollection_ExtendedString& value) {
    const Standard_ExtString characters = value.ToExtString();
    const int length = value.Length();
    std::string result;
    result.reserve(static_cast<std::size_t>(length) * 3U);

    for (int index = 0; index < length; ++index) {
        std::uint32_t code_point = static_cast<std::uint16_t>(characters[index]);
        if (code_point >= 0xd800U && code_point <= 0xdbffU && index + 1 < length) {
            const std::uint32_t low =
                static_cast<std::uint16_t>(characters[index + 1]);
            if (low >= 0xdc00U && low <= 0xdfffU) {
                code_point = 0x10000U + ((code_point - 0xd800U) << 10U) + (low - 0xdc00U);
                ++index;
            } else {
                code_point = 0xfffdU;
            }
        } else if (code_point >= 0xdc00U && code_point <= 0xdfffU) {
            code_point = 0xfffdU;
        }
        append_utf8(result, code_point);
    }
    return result;
}

std::string label_name(const TDF_Label& label) {
    Handle(TDataStd_Name) attribute;
    if (!label.FindAttribute(TDataStd_Name::GetID(), attribute)) {
        return {};
    }
    return extended_string_to_utf8(attribute->Get());
}

std::string display_name(const TDF_Label& label, const std::string& fallback) {
    const std::string name = label_name(label);
    return name.empty() ? fallback : name;
}

TCollection_ExtendedString name_with_omega(const char* ascii_prefix) {
    TCollection_ExtendedString name(ascii_prefix);
    if (name.Length() > 0) {
        name.SetValue(name.Length(), static_cast<Standard_ExtCharacter>(0x03a9));
    }
    return name;
}

std::string json_escape(const std::string& value) {
    std::ostringstream output;
    for (unsigned char character : value) {
        switch (character) {
        case '"': output << "\\\""; break;
        case '\\': output << "\\\\"; break;
        case '\b': output << "\\b"; break;
        case '\f': output << "\\f"; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default:
            if (character < 0x20U) {
                output << "\\u00" << std::hex << std::setw(2) << std::setfill('0')
                       << static_cast<unsigned int>(character) << std::dec;
            } else {
                output << static_cast<char>(character);
            }
        }
    }
    return output.str();
}

std::optional<double> source_unit_factor(std::string name) {
    std::string normalized;
    normalized.reserve(name.size());
    for (unsigned char value : name) {
        if (std::isalnum(value)) {
            normalized.push_back(static_cast<char>(std::toupper(value)));
        }
    }
    if (normalized == "METRE" || normalized == "METER" ||
        normalized == "METRES" || normalized == "METERS") return 1.0;
    if (normalized == "MILLIMETRE" || normalized == "MILLIMETER" ||
        normalized == "MILLIMETRES" || normalized == "MILLIMETERS") return 0.001;
    if (normalized == "CENTIMETRE" || normalized == "CENTIMETER" ||
        normalized == "CENTIMETRES" || normalized == "CENTIMETERS") return 0.01;
    if (normalized == "INCH" || normalized == "INCHES") return 0.0254;
    if (normalized == "FOOT" || normalized == "FEET") return 0.3048;
    if (normalized == "MICROMETRE" || normalized == "MICROMETER") return 0.000001;
    if (normalized == "KILOMETRE" || normalized == "KILOMETER") return 1000.0;
    return std::nullopt;
}

std::optional<std::string> document_unit_name(double meters_per_unit) {
    if (!std::isfinite(meters_per_unit) || meters_per_unit <= 0.0) return std::nullopt;
    const std::array<std::pair<double, const char*>, 5> supported{{
        {1.0, "meter"},
        {0.001, "millimeter"},
        {0.01, "centimeter"},
        {0.0254, "inch"},
        {0.3048, "foot"},
    }};
    for (const auto& [factor, name] : supported) {
        if (std::abs(meters_per_unit - factor) <= std::max(1.0e-12, factor * 1.0e-9)) {
            return std::string(name);
        }
    }
    return std::nullopt;
}

void append_u32(std::vector<std::uint8_t>& output, std::uint32_t value) {
    for (unsigned int shift = 0; shift < 32; shift += 8) {
        output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xffU));
    }
}

void append_u64(std::vector<std::uint8_t>& output, std::uint64_t value) {
    for (unsigned int shift = 0; shift < 64; shift += 8) {
        output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xffU));
    }
}

void overwrite_u64(std::vector<std::uint8_t>& output,
                   std::size_t offset,
                   std::uint64_t value) {
    for (unsigned int shift = 0; shift < 64; shift += 8) {
        output[offset + shift / 8U] =
            static_cast<std::uint8_t>((value >> shift) & 0xffU);
    }
}

void append_f32(std::vector<std::uint8_t>& output, float value) {
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    append_u32(output, bits);
}

std::optional<GeometryRecord> mesh_definition(
    const TDF_Label& definition,
    const std::string& definition_id,
    const std::string& record_id,
    std::vector<CylindricalFeature>& cylindrical_features,
    std::size_t& total_cylindrical_features,
    std::size_t& total_face_appearances,
    const Handle(XCAFDoc_ShapeTool)& shape_tool,
    const Handle(XCAFDoc_ColorTool)& color_tool,
    std::vector<std::string>& diagnostics) {
    TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(definition);
    if (shape.IsNull()) {
        diagnostics.push_back("NO_SHAPE:" + definition_id);
        return std::nullopt;
    }

    Bnd_Box bounds;
    BRepBndLib::Add(shape, bounds);
    const double diagonal = bounds.IsVoid() ? 1.0 : std::sqrt(bounds.SquareExtent());
    const double deflection = std::max(diagonal * 0.001, Precision::Confusion());
    BRepMesh_IncrementalMesh mesher(shape, deflection, Standard_False, 0.4, Standard_True);
    mesher.Perform();
    if (!mesher.IsDone()) {
        diagnostics.push_back("TESSELLATION_FAILED:" + definition_id);
        return std::nullopt;
    }

    std::size_t face_index = 0;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        ++face_index;
        const TopoDS_Face face = TopoDS::Face(explorer.Current());
        const BRepAdaptor_Surface surface(face, Standard_True);
        if (surface.GetType() != GeomAbs_Cylinder) {
            continue;
        }

        const double axial_scale = std::abs(surface.Trsf().ScaleFactor());
        const double first_v = surface.FirstVParameter() * axial_scale;
        const double last_v = surface.LastVParameter() * axial_scale;
        const gp_Cylinder cylinder = surface.Cylinder();
        const gp_Ax1 axis = cylinder.Axis();
        const gp_Pnt origin = axis.Location();
        const gp_Dir direction = axis.Direction();
        const double radius = cylinder.Radius();
        const std::array<double, 3> axis_origin = {
            origin.X(), origin.Y(), origin.Z()
        };
        const std::array<double, 3> axis_direction = {
            direction.X(), direction.Y(), direction.Z()
        };
        const auto non_finite = [](double value) { return !std::isfinite(value); };
        if (!std::isfinite(axial_scale) || axial_scale <= 0.0
            || !std::isfinite(first_v) || !std::isfinite(last_v) || first_v >= last_v
            || !std::isfinite(radius) || radius <= 0.0
            || std::any_of(axis_origin.begin(), axis_origin.end(), non_finite)
            || std::any_of(axis_direction.begin(), axis_direction.end(), non_finite)) {
            diagnostics.push_back(
                "CYLINDRICAL_FEATURE_SKIPPED:" + definition_id + ":face:" +
                std::to_string(face_index));
            continue;
        }
        if (cylindrical_features.size() >= MAX_CYLINDRICAL_FEATURES_PER_DEFINITION
            || total_cylindrical_features >= MAX_CYLINDRICAL_FEATURES) {
            throw std::runtime_error("cylindrical-feature limit exceeded");
        }

        CylindricalFeature feature;
        feature.source_id = "face:" + std::to_string(face_index);
        feature.axis_origin = axis_origin;
        feature.axis_direction = axis_direction;
        feature.radius = radius;
        feature.axial_extent = {first_v, last_v};
        cylindrical_features.push_back(std::move(feature));
        ++total_cylindrical_features;
    }

    GeometryRecord record;
    record.record_id = record_id;
    record.definition_id = definition_id;
    record.payload.reserve(24);
    for (char byte : std::string(MESH_MAGIC, 8)) {
        record.payload.push_back(static_cast<std::uint8_t>(byte));
    }
    append_u64(record.payload, 0);
    append_u64(record.payload, 0);

    std::uint64_t vertex_count = 0;
    std::size_t mesh_face_index = 0;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        ++mesh_face_index;
        const TopoDS_Face face = TopoDS::Face(explorer.Current());
        const std::uint64_t first_face_index = vertex_count;
        TopLoc_Location location;
        Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
        if (triangulation.IsNull()) {
            continue;
        }
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        const gp_Trsf transform = location.Transformation();
        for (Standard_Integer triangle_index = 1;
             triangle_index <= triangulation->NbTriangles(); ++triangle_index) {
            Standard_Integer a = 0;
            Standard_Integer b = 0;
            Standard_Integer c = 0;
            triangulation->Triangle(triangle_index).Get(a, b, c);
            if (reversed) {
                std::swap(b, c);
            }
            const std::array<Standard_Integer, 3> node_indices{a, b, c};
            for (Standard_Integer node_index : node_indices) {
                const gp_Pnt point = triangulation->Node(node_index).Transformed(transform);
                if (!std::isfinite(point.X()) || !std::isfinite(point.Y()) ||
                    !std::isfinite(point.Z())) {
                    diagnostics.push_back("NON_FINITE_VERTEX:" + definition_id);
                    return std::nullopt;
                }
                if (vertex_count >= MAX_VERTICES_PER_MESH) {
                    diagnostics.push_back("MESH_BYTE_LIMIT:" + definition_id);
                    return std::nullopt;
                }
                const float x = static_cast<float>(point.X());
                const float y = static_cast<float>(point.Y());
                const float z = static_cast<float>(point.Z());
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                    diagnostics.push_back("VERTEX_OUT_OF_RANGE:" + definition_id);
                    return std::nullopt;
                }
                append_f32(record.payload, x);
                append_f32(record.payload, y);
                append_f32(record.payload, z);
                ++vertex_count;
            }
        }
        const std::uint64_t face_index_count = vertex_count - first_face_index;
        if (face_index_count > 0) {
            TDF_Label face_label;
            if (shape_tool->FindSubShape(definition, face, face_label)) {
                Quantity_ColorRGBA color;
                const bool has_surface_color =
                    color_tool->GetColor(face_label, XCAFDoc_ColorSurf, color);
                const bool has_generic_color = !has_surface_color
                    && color_tool->GetColor(face_label, XCAFDoc_ColorGen, color);
                if (has_surface_color || has_generic_color) {
                    if (record.face_appearances.size() >= MAX_FACE_APPEARANCES_PER_DEFINITION
                        || total_face_appearances >= MAX_FACE_APPEARANCES) {
                        throw std::runtime_error("face appearance limit exceeded");
                    }
                    const Quantity_Color& rgb = color.GetRGB();
                    const std::array<float, 4> channels{
                        static_cast<float>(rgb.Red()),
                        static_cast<float>(rgb.Green()),
                        static_cast<float>(rgb.Blue()),
                        color.Alpha(),
                    };
                    if (std::any_of(channels.begin(), channels.end(), [](float channel) {
                            return !std::isfinite(channel) || channel < 0.0F || channel > 1.0F;
                        })) {
                        diagnostics.push_back(
                            "INVALID_FACE_COLOR:" + definition_id + ":face:" +
                            std::to_string(mesh_face_index));
                    } else {
                        record.face_appearances.push_back({
                            "face:" + std::to_string(mesh_face_index),
                            first_face_index,
                            face_index_count,
                            channels,
                        });
                        ++total_face_appearances;
                    }
                }
            }
        }
    }

    if (vertex_count == 0 || (vertex_count % 3U) != 0U) {
        diagnostics.push_back("NO_TRIANGLES:" + definition_id);
        return std::nullopt;
    }

    // This tessellator emits three distinct vertices per triangle, so a
    // sequential index buffer is sufficient. Generate indices directly into
    // the final payload instead of holding a second temporary index vector.
    for (std::uint64_t index = 0; index < vertex_count; ++index) {
        append_u32(record.payload, static_cast<std::uint32_t>(index));
    }
    record.vertex_count = vertex_count;
    record.index_count = vertex_count;
    overwrite_u64(record.payload, 8, record.vertex_count);
    overwrite_u64(record.payload, 16, record.index_count);

    if (record.payload.size() > MAX_MESH_RECORD_BYTES) {
        diagnostics.push_back("MESH_BYTE_LIMIT:" + definition_id);
        return std::nullopt;
    }
    return record;
}

std::optional<std::array<float, 4>> definition_surface_color(
    const TDF_Label& label,
    const Handle(XCAFDoc_ColorTool)& color_tool) {
    Quantity_ColorRGBA color;
    if (!color_tool->GetColor(label, XCAFDoc_ColorSurf, color)
        && !color_tool->GetColor(label, XCAFDoc_ColorGen, color)) {
        return std::nullopt;
    }

    const Quantity_Color& rgb = color.GetRGB();
    const std::array<float, 4> channels{
        static_cast<float>(rgb.Red()),
        static_cast<float>(rgb.Green()),
        static_cast<float>(rgb.Blue()),
        color.Alpha(),
    };
    if (std::any_of(channels.begin(), channels.end(), [](float channel) {
            return !std::isfinite(channel) || channel < 0.0F || channel > 1.0F;
        })) {
        return std::nullopt;
    }
    return channels;
}

std::size_t ensure_definition(
    const TDF_Label& label,
    BuildState& state,
    const Handle(XCAFDoc_ShapeTool)& shape_tool) {
    const std::string entry = label_entry(label);
    const auto found = state.definitions_by_label.find(entry);
    if (found != state.definitions_by_label.end()) {
        return found->second;
    }
    if (state.definitions.size() >= MAX_DEFINITIONS) {
        throw std::runtime_error("definition limit exceeded");
    }

    Definition definition;
    if (entry.size() > MAX_RECORD_ID_BYTES - 2U) {
        throw std::runtime_error("definition source ID limit exceeded");
    }
    definition.source_id = "D:" + entry;
    definition.name = display_name(label, "Definition " + entry);
    definition.kind = XCAFDoc_ShapeTool::IsAssembly(label) ? "assembly" : "part";
    definition.source_label = entry;
    definition.surface_color_rgba_srgb = definition_surface_color(label, state.color_tool);
    if (definition.kind == "part") {
        const std::string record_id = "G:" + entry;
        auto geometry = mesh_definition(
            label,
            definition.source_id,
            record_id,
            definition.cylindrical_features,
            state.total_cylindrical_features,
            state.total_face_appearances,
            shape_tool,
            state.color_tool,
            state.diagnostics);
        if (geometry.has_value()) {
            if (state.geometry.size() >= MAX_GEOMETRY_RECORDS) {
                throw std::runtime_error("geometry-record limit exceeded");
            }
            state.total_mesh_bytes += geometry->payload.size();
            if (state.total_mesh_bytes > MAX_TOTAL_PAYLOAD_BYTES) {
                throw std::runtime_error("aggregate mesh payload limit exceeded");
            }
            definition.geometry_record_id = record_id;
            state.geometry.push_back(std::move(*geometry));
        }
    }

    const std::size_t index = state.definitions.size();
    state.definitions_by_label.emplace(entry, index);
    state.definitions.push_back(std::move(definition));
    return index;
}

void add_occurrence(const TDF_Label& definition_label,
                    const std::string& occurrence_id,
                    const std::optional<std::string>& parent_occurrence_id,
                    const std::string& occurrence_name,
                    const gp_Trsf& local_to_parent,
                    std::size_t depth,
                    BuildState& state,
                    const Handle(XCAFDoc_ShapeTool)& shape_tool) {
    if (depth > MAX_HIERARCHY_DEPTH) {
        throw std::runtime_error("assembly hierarchy depth limit exceeded");
    }
    if (state.occurrences.size() >= MAX_OCCURRENCES) {
        throw std::runtime_error("occurrence limit exceeded");
    }
    if (occurrence_id.size() > MAX_RECORD_ID_BYTES) {
        throw std::runtime_error("occurrence source ID limit exceeded");
    }
    if (occurrence_name.size() > MAX_RECORD_ID_BYTES) {
        throw std::runtime_error("occurrence name exceeds 4096 bytes");
    }

    const std::string entry = label_entry(definition_label);
    const std::size_t definition_index = ensure_definition(definition_label, state, shape_tool);
    const std::string definition_id = state.definitions[definition_index].source_id;
    state.occurrences.push_back({
        occurrence_id,
        definition_id,
        parent_occurrence_id,
        occurrence_name.empty() ? state.definitions[definition_index].name : occurrence_name,
        local_to_parent,
    });

    if (!XCAFDoc_ShapeTool::IsAssembly(definition_label)) {
        return;
    }
    if (!state.active_assembly_path.insert(entry).second) {
        throw std::runtime_error("recursive assembly definition cycle");
    }

    TDF_LabelSequence components;
    XCAFDoc_ShapeTool::GetComponents(definition_label, components);
    for (Standard_Integer index = 1; index <= components.Length(); ++index) {
        const TDF_Label component = components.Value(index);
        TDF_Label referred_definition;
        if (!XCAFDoc_ShapeTool::GetReferredShape(component, referred_definition)) {
            state.diagnostics.push_back("UNRESOLVED_COMPONENT:" + label_entry(component));
            continue;
        }
        const std::string component_entry = label_entry(component);
        const std::string child_occurrence_id = occurrence_id + "/" + component_entry;
        const std::string child_name = display_name(
            component,
            display_name(referred_definition, "Occurrence " + component_entry));
        const gp_Trsf placement = XCAFDoc_ShapeTool::GetLocation(component).Transformation();
        add_occurrence(
            referred_definition,
            child_occurrence_id,
            std::optional<std::string>(occurrence_id),
            child_name,
            placement,
            depth + 1,
            state,
            shape_tool);
    }
    state.active_assembly_path.erase(entry);
}

std::string matrix_json(const gp_Trsf& transform) {
    std::ostringstream output;
    output << '[';
    for (Standard_Integer row = 1; row <= 3; ++row) {
        if (row != 1) output << ',';
        output << '[';
        for (Standard_Integer column = 1; column <= 4; ++column) {
            if (column != 1) output << ',';
            output << std::setprecision(17) << transform.Value(row, column);
        }
        output << ']';
    }
    output << ",[0,0,0,1]]";
    return output.str();
}

void enforce_manifest_budget(std::ostringstream& output) {
    const std::streamoff length = output.tellp();
    if (length < 0 || length > static_cast<std::streamoff>(MAX_MANIFEST_BYTES)) {
        throw std::runtime_error("manifest byte limit exceeded");
    }
}

std::string build_manifest(const std::string& source_sha256,
                           const std::string& source_format,
                           const std::string& document_length_unit,
                           const std::vector<FileUnit>& file_units,
                           const BuildState& state) {
    std::ostringstream output;
    output << std::setprecision(17);
    output << '{'
           << "\"protocol_version\":" << PROTOCOL_VERSION << ','
           << "\"source_format\":\"" << json_escape(source_format) << "\","
           << "\"source_document_sha256\":\"" << json_escape(source_sha256) << "\","
           << "\"backend\":{\"occt_version\":\"" << json_escape(OCC_VERSION_COMPLETE)
           << "\",\"helper_version\":\"mechalab-xcaf-2\"},"
           << "\"step_schema\":null,"
           << "\"file_length_units\":[";
    for (std::size_t index = 0; index < file_units.size(); ++index) {
        if (index != 0) output << ',';
        output << "{\"name\":\"" << json_escape(file_units[index].name)
               << "\",\"meters_per_unit\":" << file_units[index].meters_per_unit << '}';
    }
    output << "],\"document_length_unit\":\"" << json_escape(document_length_unit) << "\","
           << "\"coordinate_convention\":\"right_handed_z_up\","
           << "\"definitions\":[";
    for (std::size_t index = 0; index < state.definitions.size(); ++index) {
        if (index != 0) output << ',';
        const auto& definition = state.definitions[index];
        output << "{\"source_id\":\"" << json_escape(definition.source_id)
               << "\",\"name\":\"" << json_escape(definition.name)
               << "\",\"kind\":\"" << definition.kind << "\",\"geometry_record_id\":";
        if (definition.geometry_record_id.has_value()) {
            output << '"' << json_escape(*definition.geometry_record_id) << '"';
        } else {
            output << "null";
        }
        if (definition.surface_color_rgba_srgb.has_value()) {
            const auto& color = *definition.surface_color_rgba_srgb;
            output << ",\"appearance_status\":\"preserved\","
                   << "\"surface_color_rgba_srgb\":["
                   << color[0] << ',' << color[1] << ',' << color[2] << ',' << color[3] << ']';
        } else {
            output << ",\"appearance_status\":\"not_supported\","
                   << "\"surface_color_rgba_srgb\":null";
        }
        output << ",\"source_label\":\"" << json_escape(definition.source_label)
               << "\",\"cylindrical_features\":[";
        for (std::size_t feature_index = 0;
             feature_index < definition.cylindrical_features.size();
             ++feature_index) {
            if (feature_index != 0) output << ',';
            const auto& feature = definition.cylindrical_features[feature_index];
            output << "{\"source_id\":\"" << json_escape(feature.source_id)
                   << "\",\"axis_origin\":[" << feature.axis_origin[0] << ','
                   << feature.axis_origin[1] << ',' << feature.axis_origin[2]
                   << "],\"axis_direction\":[" << feature.axis_direction[0] << ','
                   << feature.axis_direction[1] << ',' << feature.axis_direction[2]
                   << "],\"radius\":" << feature.radius
                   << ",\"axial_extent\":[" << feature.axial_extent[0] << ','
                   << feature.axial_extent[1] << "]}";
            enforce_manifest_budget(output);
        }
        output << "]}";
        enforce_manifest_budget(output);
    }
    output << "],\"occurrences\":[";
    for (std::size_t index = 0; index < state.occurrences.size(); ++index) {
        if (index != 0) output << ',';
        const auto& occurrence = state.occurrences[index];
        output << "{\"source_id\":\"" << json_escape(occurrence.source_id)
               << "\",\"definition_id\":\"" << json_escape(occurrence.definition_id)
               << "\",\"parent_occurrence_id\":";
        if (occurrence.parent_occurrence_id.has_value()) {
            output << '"' << json_escape(*occurrence.parent_occurrence_id) << '"';
        } else {
            output << "null";
        }
        output << ",\"name\":\"" << json_escape(occurrence.name)
               << "\",\"transform_local_to_parent\":" << matrix_json(occurrence.local_to_parent)
               << ",\"placement_status\":\"resolved\"}";
        enforce_manifest_budget(output);
    }
    output << "],\"diagnostics\":[";
    for (std::size_t index = 0; index < state.diagnostics.size(); ++index) {
        if (index != 0) output << ',';
        output << "{\"code\":\"" << json_escape(state.diagnostics[index])
               << "\",\"message\":\"No usable tessellation was produced for this source record.\"}";
        enforce_manifest_budget(output);
    }
    output << "],\"geometry_records\":[";
    for (std::size_t index = 0; index < state.geometry.size(); ++index) {
        if (index != 0) output << ',';
        const auto& geometry = state.geometry[index];
        output << "{\"record_id\":\"" << json_escape(geometry.record_id)
               << "\",\"definition_id\":\"" << json_escape(geometry.definition_id)
               << "\",\"mesh_encoding\":\"MLMESH01\",\"vertex_count\":" << geometry.vertex_count
               << ",\"index_count\":" << geometry.index_count
               << ",\"payload_byte_length\":" << geometry.payload.size()
               << ",\"face_appearances\":[";
        for (std::size_t face_index = 0;
             face_index < geometry.face_appearances.size();
             ++face_index) {
            if (face_index != 0) output << ',';
            const auto& face = geometry.face_appearances[face_index];
            output << "{\"source_id\":\"" << json_escape(face.source_id)
                   << "\",\"first_index\":" << face.first_index
                   << ",\"index_count\":" << face.index_count
                   << ",\"base_color_srgba\":["
                   << face.base_color_srgba[0] << ','
                   << face.base_color_srgba[1] << ','
                   << face.base_color_srgba[2] << ','
                   << face.base_color_srgba[3] << "]}";
            enforce_manifest_budget(output);
        }
        output << "]}";
        enforce_manifest_budget(output);
    }
    output << "]}";
    enforce_manifest_budget(output);
    return output.str();
}

bool write_bytes(std::FILE* output, const void* bytes, std::size_t size) {
    return std::fwrite(bytes, 1, size, output) == size;
}

bool write_u32(std::FILE* output, std::uint32_t value) {
    std::array<std::uint8_t, 4> bytes{};
    for (unsigned int shift = 0; shift < 32; shift += 8) {
        bytes[shift / 8] = static_cast<std::uint8_t>((value >> shift) & 0xffU);
    }
    return write_bytes(output, bytes.data(), bytes.size());
}

bool write_u64(std::FILE* output, std::uint64_t value) {
    std::array<std::uint8_t, 8> bytes{};
    for (unsigned int shift = 0; shift < 64; shift += 8) {
        bytes[shift / 8] = static_cast<std::uint8_t>((value >> shift) & 0xffU);
    }
    return write_bytes(output, bytes.data(), bytes.size());
}

bool write_frame(std::FILE* output, const std::string& manifest, const BuildState& state) {
    if (manifest.size() > MAX_MANIFEST_BYTES ||
        state.geometry.size() > MAX_GEOMETRY_RECORDS ||
        manifest.size() > MAX_TOTAL_PAYLOAD_BYTES ||
        state.total_mesh_bytes > MAX_TOTAL_PAYLOAD_BYTES - manifest.size()) {
        return false;
    }

    // Match the Rust decoder's aggregate payload budget, which includes the
    // manifest, repeated record IDs, and mesh bytes (but not framing headers).
    std::size_t total_payload_bytes = manifest.size();
    for (const auto& geometry : state.geometry) {
        if (geometry.record_id.empty() ||
            geometry.record_id.size() > MAX_RECORD_ID_BYTES ||
            geometry.payload.size() > MAX_MESH_RECORD_BYTES ||
            geometry.record_id.size() > MAX_TOTAL_PAYLOAD_BYTES - total_payload_bytes) {
            return false;
        }
        total_payload_bytes += geometry.record_id.size();
        if (geometry.payload.size() > MAX_TOTAL_PAYLOAD_BYTES - total_payload_bytes) {
            return false;
        }
        total_payload_bytes += geometry.payload.size();
    }
    if (total_payload_bytes > MAX_TOTAL_PAYLOAD_BYTES) {
        return false;
    }

    if (!write_bytes(output, "MLXCAF01", 8) ||
        !write_u32(output, PROTOCOL_VERSION) ||
        !write_u64(output, static_cast<std::uint64_t>(manifest.size())) ||
        !write_bytes(output, manifest.data(), manifest.size()) ||
        !write_u32(output, static_cast<std::uint32_t>(state.geometry.size()))) {
        return false;
    }
    for (const auto& geometry : state.geometry) {
        if (!write_u32(output, static_cast<std::uint32_t>(geometry.record_id.size())) ||
            !write_bytes(output, geometry.record_id.data(), geometry.record_id.size()) ||
            !write_u64(output, static_cast<std::uint64_t>(geometry.payload.size())) ||
            !write_bytes(output, geometry.payload.data(), geometry.payload.size())) {
            return false;
        }
    }
    return std::fflush(output) == 0;
}

std::optional<std::string> sha256_file(const std::string& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return std::nullopt;
    }

    using DigestContext = std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)>;
    DigestContext context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    if (!context || EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1) {
        return std::nullopt;
    }

    std::array<unsigned char, 64U * 1024U> buffer{};
    std::uint64_t total_bytes = 0;
    while (input) {
        input.read(reinterpret_cast<char*>(buffer.data()),
                   static_cast<std::streamsize>(buffer.size()));
        const std::streamsize count = input.gcount();
        if (count > 0) {
            const auto chunk_bytes = static_cast<std::uint64_t>(count);
            if (chunk_bytes > MAX_SOURCE_FILE_BYTES - total_bytes) {
                return std::nullopt;
            }
            total_bytes += chunk_bytes;
            if (EVP_DigestUpdate(
                    context.get(),
                    buffer.data(),
                    static_cast<std::size_t>(count)) != 1) {
                return std::nullopt;
            }
        }
    }
    if (!input.eof()) {
        return std::nullopt;
    }

    std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
    unsigned int digest_length = 0;
    if (EVP_DigestFinal_ex(context.get(), digest.data(), &digest_length) != 1 ||
        digest_length != 32U) {
        return std::nullopt;
    }

    std::ostringstream hex;
    hex << std::hex << std::setfill('0');
    for (unsigned int index = 0; index < digest_length; ++index) {
        hex << std::setw(2) << static_cast<unsigned int>(digest[index]);
    }
    return hex.str();
}

int export_xcaf_document(const Handle(TDocStd_Document)& document,
                          const std::string& source_sha256,
                          const std::string& source_format,
                          const std::vector<FileUnit>& file_units,
                          std::FILE* wire) {
    Standard_Real document_unit_meters = 0.0;
    if (!XCAFDoc_DocumentTool::GetLengthUnit(document, document_unit_meters)) {
        std::fprintf(stderr, "OCCT/XCAF helper: transferred document has no length-unit metadata.\n");
        return 2;
    }
    const auto document_unit = document_unit_name(document_unit_meters);
    if (!document_unit.has_value()) {
        std::fprintf(stderr, "OCCT/XCAF helper: unsupported document unit factor %.17g.\n",
                     document_unit_meters);
        return 2;
    }

    BuildState state;
    // OCCT 7.6 exposes the RGBA lookup as an instance method; newer
    // versions also permit this call through the document's ColorTool.
    state.color_tool = XCAFDoc_DocumentTool::ColorTool(document->Main());
    Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(document->Main());
    TDF_LabelSequence free_shapes;
    shape_tool->GetFreeShapes(free_shapes);
    if (free_shapes.IsEmpty()) {
        std::fprintf(stderr, "OCCT/XCAF helper: source document contains no free shapes.\n");
        return 1;
    }

    for (Standard_Integer index = 1; index <= free_shapes.Length(); ++index) {
        const TDF_Label root = free_shapes.Value(index);
        const std::string root_entry = label_entry(root);
        const std::string root_occurrence_id = "O:" + root_entry;
        const std::string root_name = display_name(root, "Root " + root_entry);
        const gp_Trsf root_placement = XCAFDoc_ShapeTool::GetLocation(root).Transformation();
        add_occurrence(
            root, root_occurrence_id, std::nullopt, root_name, root_placement, 1, state, shape_tool);
    }

    if (state.definitions.empty() || state.occurrences.empty()) {
        std::fprintf(stderr, "OCCT/XCAF helper: no definitions or occurrences were extracted.\n");
        return 1;
    }

    const std::string manifest =
        build_manifest(source_sha256, source_format, *document_unit, file_units, state);
    if (!write_frame(wire, manifest, state)) {
        std::fprintf(stderr, "OCCT/XCAF helper: protocol frame exceeded its size budget or could not be written.\n");
        return 3;
    }
    return 0;
}

int run_helper(const std::string& input_path,
               const std::string& source_sha256,
               std::FILE* wire) {
    STEPCAFControl_Controller::Init();
    STEPCAFControl_Reader reader;
    reader.SetColorMode(true);
    reader.SetNameMode(true);
    reader.SetLayerMode(true);
    if (reader.ReadFile(input_path.c_str()) != IFSelect_RetDone) {
        std::fprintf(stderr, "STEP/XCAF helper: OCCT could not read the STEP file.\n");
        return 1;
    }

    Handle(TDocStd_Document) document;
    XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
    if (!reader.Transfer(document)) {
        std::fprintf(stderr, "STEP/XCAF helper: OCCT could not transfer the STEP document.\n");
        return 1;
    }

    TColStd_SequenceOfAsciiString length_units;
    TColStd_SequenceOfAsciiString angle_units;
    TColStd_SequenceOfAsciiString solid_angle_units;
    reader.ChangeReader().FileUnits(length_units, angle_units, solid_angle_units);
    if (length_units.IsEmpty() || length_units.Length() > 32) {
        std::fprintf(stderr, "STEP/XCAF helper: source length-unit metadata is missing or excessive.\n");
        return 2;
    }
    std::vector<FileUnit> file_units;
    for (Standard_Integer index = 1; index <= length_units.Length(); ++index) {
        const std::string name = length_units.Value(index).ToCString();
        const auto factor = source_unit_factor(name);
        if (!factor.has_value()) {
            std::fprintf(stderr, "STEP/XCAF helper: unsupported source length unit %s.\n", name.c_str());
            return 2;
        }
        file_units.push_back({name, *factor});
    }

    return export_xcaf_document(document, source_sha256, "step", file_units, wire);
}

int run_iges_helper(const std::string& input_path,
                    const std::string& source_sha256,
                    std::FILE* wire) {
    // IGES translation uses legacy process-global OCCT state. Each helper
    // invocation handles one file in an isolated process, so this state is
    // never shared by concurrently importing files inside the MechaLab process.
    IGESControl_Controller::Init();
    IGESCAFControl_Reader reader;
    reader.SetColorMode(true);
    reader.SetNameMode(true);
    reader.SetLayerMode(true);
    if (reader.ReadFile(input_path.c_str()) != IFSelect_RetDone) {
        std::fprintf(stderr, "IGES/XCAF helper: OCCT could not read the IGES file.\n");
        return 1;
    }

    Handle(TDocStd_Document) document;
    XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
    if (!reader.Transfer(document)) {
        std::fprintf(stderr, "IGES/XCAF helper: OCCT could not transfer the IGES document.\n");
        return 1;
    }

    const Handle(IGESData_IGESModel) model = reader.IGESModel();
    if (model.IsNull()) {
        std::fprintf(stderr, "IGES/XCAF helper: IGES reader returned no source model.\n");
        return 1;
    }
    const IGESData_GlobalSection& global_section = model->GlobalSection();
    const auto unit_name = global_section.UnitName();
    // UnitValue is measured in the process' current OCCT Cascade length unit
    // (millimeters by default), not inherently in meters. Convert that base
    // unit to meters explicitly before persisting source-unit provenance.
    const double meters_per_cascade_unit =
        UnitsMethods::GetCasCadeLengthUnit(UnitsMethods_LengthUnit_Meter);
    const double meters_per_unit =
        global_section.UnitValue() * meters_per_cascade_unit;
    if (unit_name.IsNull() || !std::isfinite(meters_per_unit) || meters_per_unit <= 0.0) {
        std::fprintf(stderr, "IGES/XCAF helper: source global section has invalid unit metadata.\n");
        return 2;
    }

    std::vector<FileUnit> file_units;
    file_units.push_back({unit_name->ToCString(), meters_per_unit});
    return export_xcaf_document(document, source_sha256, "iges", file_units, wire);
}

int write_test_fixture(const std::string& path) {
    STEPCAFControl_Controller::Init();
    Handle(TDocStd_Document) document;
    XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
    XCAFDoc_DocumentTool::SetLengthUnit(document, 0.001);

    Handle(XCAFDoc_ShapeTool) shape_tool =
        XCAFDoc_DocumentTool::ShapeTool(document->Main());
    const TopoDS_Shape cylinder = BRepPrimAPI_MakeCylinder(5.0, 20.0).Shape();
    const TDF_Label definition = shape_tool->AddShape(cylinder, Standard_False);
    TDataStd_Name::Set(definition, TCollection_ExtendedString("Shared cylinder definition"));
    Handle(XCAFDoc_ColorTool) color_tool =
        XCAFDoc_DocumentTool::ColorTool(document->Main());
    color_tool->SetColor(
        definition,
        Quantity_ColorRGBA(0.2F, 0.4F, 0.8F, 1.0F),
        XCAFDoc_ColorSurf);
    std::size_t fixture_face_number = 0;
    for (TopExp_Explorer explorer(cylinder, TopAbs_FACE); explorer.More(); explorer.Next()) {
        ++fixture_face_number;
        if (fixture_face_number > 2) {
            break;
        }
        const TDF_Label face_label =
            shape_tool->AddSubShape(definition, explorer.Current());
        const Quantity_ColorRGBA face_color = fixture_face_number == 1
            ? Quantity_ColorRGBA(0.95F, 0.15F, 0.10F, 1.0F)
            : Quantity_ColorRGBA(0.10F, 0.90F, 0.20F, 1.0F);
        color_tool->SetColor(face_label, face_color, XCAFDoc_ColorSurf);
    }

    const TDF_Label assembly = shape_tool->NewShape();
    TDataStd_Name::Set(assembly, name_with_omega("Fixture assembly ?"));

    gp_Trsf left_transform;
    left_transform.SetTranslation(gp_Vec(20.0, 0.0, 0.0));
    const TDF_Label left_component = shape_tool->AddComponent(
        assembly,
        definition,
        TopLoc_Location(left_transform));
    TDataStd_Name::Set(left_component, name_with_omega("Left instance ?"));

    gp_Trsf right_transform;
    right_transform.SetTranslation(gp_Vec(-20.0, 0.0, 0.0));
    const TDF_Label right_component = shape_tool->AddComponent(
        assembly,
        definition,
        TopLoc_Location(right_transform));
    TDataStd_Name::Set(right_component, name_with_omega("Right instance ?"));

    // Reuse one subassembly definition twice. Its internal component label is
    // the same under both placements, but the imported occurrence paths must
    // remain distinct because each is instantiated beneath a different parent.
    const TDF_Label reusable_subassembly = shape_tool->NewShape();
    TDataStd_Name::Set(
        reusable_subassembly,
        name_with_omega("Reusable subassembly ?"));

    gp_Trsf inner_part_transform;
    inner_part_transform.SetTranslation(gp_Vec(5.0, 0.0, 0.0));
    const TDF_Label inner_part_component = shape_tool->AddComponent(
        reusable_subassembly,
        definition,
        TopLoc_Location(inner_part_transform));
    TDataStd_Name::Set(
        inner_part_component,
        name_with_omega("Shared inner part ?"));

    gp_Trsf left_subassembly_transform;
    left_subassembly_transform.SetTranslation(gp_Vec(40.0, 0.0, 0.0));
    const TDF_Label left_subassembly_instance = shape_tool->AddComponent(
        assembly,
        reusable_subassembly,
        TopLoc_Location(left_subassembly_transform));
    TDataStd_Name::Set(
        left_subassembly_instance,
        name_with_omega("Left module ?"));

    gp_Trsf right_subassembly_transform;
    right_subassembly_transform.SetRotation(
        gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)),
        1.57079632679489661923);
    right_subassembly_transform.SetTranslationPart(gp_Vec(-40.0, 0.0, 0.0));
    const TDF_Label right_subassembly_instance = shape_tool->AddComponent(
        assembly,
        reusable_subassembly,
        TopLoc_Location(right_subassembly_transform));
    TDataStd_Name::Set(
        right_subassembly_instance,
        name_with_omega("Right module ?"));

    shape_tool->UpdateAssemblies();
    STEPCAFControl_Writer writer;
    writer.SetNameMode(true);
    writer.SetColorMode(true);
    if (!writer.Transfer(document, STEPControl_AsIs)) {
        std::fprintf(stderr, "STEP/XCAF helper: could not transfer generated fixture to STEP.\n");
        return 1;
    }
    const IFSelect_ReturnStatus status = writer.Write(path.c_str());
    if (status != IFSelect_RetDone) {
        std::fprintf(stderr, "STEP/XCAF helper: could not write generated fixture.\n");
        return 1;
    }
    return 0;
}

int write_test_iges_fixture(const std::string& path) {
    IGESControl_Controller::Init();
    Handle(TDocStd_Document) document;
    XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
    XCAFDoc_DocumentTool::SetLengthUnit(document, 0.001);

    Handle(XCAFDoc_ShapeTool) shape_tool =
        XCAFDoc_DocumentTool::ShapeTool(document->Main());
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(12.0, 8.0, 4.0).Shape();
    const TDF_Label part = shape_tool->AddShape(box, Standard_False);
    TDataStd_Name::Set(part, name_with_omega("IGES fixture block ?"));

    IGESCAFControl_Writer writer;
    writer.SetColorMode(true);
    writer.SetNameMode(true);
    writer.SetLayerMode(true);
    if (!writer.Transfer(document)) {
        std::fprintf(stderr, "IGES/XCAF helper: could not transfer generated fixture to IGES.\n");
        return 1;
    }
    if (writer.Write(path.c_str()) != IFSelect_RetDone) {
        std::fprintf(stderr, "IGES/XCAF helper: could not write generated fixture.\n");
        return 1;
    }
    return 0;
}


constexpr std::size_t MAX_PRISM_REQUEST_BYTES = 2U * 1024U * 1024U;
constexpr std::uint32_t PRISM_PROTOCOL_VERSION = 1;
constexpr std::size_t MAX_PROFILE_POINTS = 16'384;
constexpr std::size_t MAX_PROFILE_HOLES = 1'024;

struct ProfileLoop2d {
    std::vector<std::array<double, 2>> points;
    double signed_area = 0.0;
};

bool read_u32_le(const std::vector<std::uint8_t>& bytes,
                 std::size_t& offset,
                 std::uint32_t& value) {
    if (offset > bytes.size() || bytes.size() - offset < 4) {
        return false;
    }
    value = 0;
    for (unsigned int shift = 0; shift < 32; shift += 8) {
        value |= static_cast<std::uint32_t>(bytes[offset++]) << shift;
    }
    return true;
}

bool read_f64_le(const std::vector<std::uint8_t>& bytes,
                 std::size_t& offset,
                 double& value) {
    if (offset > bytes.size() || bytes.size() - offset < 8) {
        return false;
    }
    std::uint64_t bits = 0;
    for (unsigned int shift = 0; shift < 64; shift += 8) {
        bits |= static_cast<std::uint64_t>(bytes[offset++]) << shift;
    }
    std::memcpy(&value, &bits, sizeof(value));
    return true;
}

bool read_profile_loop(const std::vector<std::uint8_t>& bytes,
                       std::size_t& offset,
                       std::size_t& total_points,
                       ProfileLoop2d& loop) {
    std::uint32_t point_count = 0;
    if (!read_u32_le(bytes, offset, point_count) || point_count < 3 ||
        point_count > MAX_PROFILE_POINTS ||
        point_count > MAX_PROFILE_POINTS - total_points) {
        return false;
    }

    loop.points.reserve(point_count);
    for (std::uint32_t index = 0; index < point_count; ++index) {
        std::array<double, 2> point{};
        if (!read_f64_le(bytes, offset, point[0]) ||
            !read_f64_le(bytes, offset, point[1]) ||
            !std::isfinite(point[0]) || !std::isfinite(point[1]) ||
            std::abs(point[0]) > 1.0e6 || std::abs(point[1]) > 1.0e6) {
            return false;
        }
        loop.points.push_back(point);
    }

    total_points += point_count;
    double twice_area = 0.0;
    for (std::size_t index = 0; index < loop.points.size(); ++index) {
        const auto& first = loop.points[index];
        const auto& second = loop.points[(index + 1) % loop.points.size()];
        const double dx = second[0] - first[0];
        const double dy = second[1] - first[1];
        if (!std::isfinite(dx) || !std::isfinite(dy) ||
            std::hypot(dx, dy) <= 1.0e-9) {
            return false;
        }
        twice_area += first[0] * second[1] - second[0] * first[1];
    }
    loop.signed_area = 0.5 * twice_area;
    return std::isfinite(loop.signed_area) && std::abs(loop.signed_area) > 1.0e-16;
}

TopoDS_Wire make_profile_wire(const ProfileLoop2d& loop, bool outer_boundary) {
    BRepBuilderAPI_MakePolygon polygon;
    for (const auto& point : loop.points) {
        polygon.Add(gp_Pnt(point[0], point[1], 0.0));
    }
    polygon.Close();
    if (!polygon.IsDone()) {
        throw std::runtime_error("OCCT could not construct a closed profile wire");
    }

    TopoDS_Wire wire = polygon.Wire();
    const bool should_be_counter_clockwise = outer_boundary;
    const bool is_counter_clockwise = loop.signed_area > 0.0;
    if (should_be_counter_clockwise != is_counter_clockwise) {
        wire = TopoDS::Wire(wire.Reversed());
    }
    return wire;
}

int create_prism_from_profile(const std::string& request_path,
                              const std::string& brep_path) {
    try {
        const auto request_size = std::filesystem::file_size(request_path);
        if (request_size < 8U + 4U + 8U + 4U ||
            request_size > MAX_PRISM_REQUEST_BYTES) {
            std::fprintf(stderr, "CAD prism helper: profile request size is invalid.\n");
            return 64;
        }

        std::ifstream request_file(request_path, std::ios::binary);
        if (!request_file) {
            std::fprintf(stderr, "CAD prism helper: could not open profile request.\n");
            return 1;
        }
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(request_size));
        request_file.read(reinterpret_cast<char*>(bytes.data()),
                          static_cast<std::streamsize>(bytes.size()));
        if (!request_file || request_file.gcount() != static_cast<std::streamsize>(bytes.size())) {
            std::fprintf(stderr, "CAD prism helper: could not read complete profile request.\n");
            return 1;
        }

        if (std::memcmp(bytes.data(), "MLPRSM01", 8) != 0) {
            std::fprintf(stderr, "CAD prism helper: unsupported profile request magic.\n");
            return 64;
        }

        std::size_t offset = 8;
        std::uint32_t version = 0;
        std::uint32_t hole_count = 0;
        double height_m = 0.0;
        if (!read_u32_le(bytes, offset, version) ||
            !read_f64_le(bytes, offset, height_m) ||
            !read_u32_le(bytes, offset, hole_count) ||
            version != PRISM_PROTOCOL_VERSION ||
            !std::isfinite(height_m) || height_m <= 1.0e-7 ||
            height_m > 1.0e6 || hole_count > MAX_PROFILE_HOLES) {
            std::fprintf(stderr, "CAD prism helper: profile request header is invalid.\n");
            return 64;
        }

        std::size_t total_points = 0;
        ProfileLoop2d outer;
        if (!read_profile_loop(bytes, offset, total_points, outer)) {
            std::fprintf(stderr, "CAD prism helper: outer profile loop is invalid.\n");
            return 64;
        }

        std::vector<ProfileLoop2d> holes;
        holes.reserve(hole_count);
        for (std::uint32_t index = 0; index < hole_count; ++index) {
            ProfileLoop2d hole;
            if (!read_profile_loop(bytes, offset, total_points, hole)) {
                std::fprintf(stderr, "CAD prism helper: hole profile loop is invalid.\n");
                return 64;
            }
            holes.push_back(std::move(hole));
        }
        if (offset != bytes.size()) {
            std::fprintf(stderr, "CAD prism helper: profile request contains trailing data.\n");
            return 64;
        }

        const TopoDS_Wire outer_wire = make_profile_wire(outer, true);
        BRepBuilderAPI_MakeFace face_builder(
            gp_Pln(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)),
            outer_wire,
            Standard_True);
        for (const auto& hole : holes) {
            face_builder.Add(make_profile_wire(hole, false));
        }
        if (!face_builder.IsDone()) {
            std::fprintf(stderr, "CAD prism helper: OCCT could not construct the profile face.\n");
            return 2;
        }

        const TopoDS_Face face = face_builder.Face();
        if (!BRepCheck_Analyzer(face).IsValid()) {
            std::fprintf(stderr, "CAD prism helper: OCCT rejected the profile face as invalid.\n");
            return 2;
        }

        BRepPrimAPI_MakePrism prism(face, gp_Vec(0.0, 0.0, height_m));
        if (!prism.IsDone()) {
            std::fprintf(stderr, "CAD prism helper: OCCT prism construction did not complete.\n");
            return 2;
        }
        const TopoDS_Shape solid_shape = prism.Shape();
        if (!BRepCheck_Analyzer(solid_shape).IsValid()) {
            std::fprintf(stderr, "CAD prism helper: OCCT rejected the prism as invalid.\n");
            return 2;
        }

        std::size_t solid_count = 0;
        std::size_t face_count = 0;
        for (TopExp_Explorer explorer(solid_shape, TopAbs_SOLID);
             explorer.More(); explorer.Next()) {
            ++solid_count;
        }
        for (TopExp_Explorer explorer(solid_shape, TopAbs_FACE);
             explorer.More(); explorer.Next()) {
            ++face_count;
        }
        if (solid_count != 1 || face_count < 6) {
            std::fprintf(stderr, "CAD prism helper: generated shape topology is incomplete.\n");
            return 2;
        }

        GProp_GProps volume_properties;
        BRepGProp::VolumeProperties(solid_shape, volume_properties);
        const double volume_m3 = volume_properties.Mass();
        if (!std::isfinite(volume_m3) || volume_m3 <= 0.0) {
            std::fprintf(stderr, "CAD prism helper: generated solid has invalid volume.\n");
            return 2;
        }

        Bnd_Box bounds;
        BRepBndLib::Add(solid_shape, bounds);
        if (bounds.IsVoid()) {
            std::fprintf(stderr, "CAD prism helper: generated solid has no finite bounds.\n");
            return 2;
        }
        double xmin = 0.0, ymin = 0.0, zmin = 0.0;
        double xmax = 0.0, ymax = 0.0, zmax = 0.0;
        bounds.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        const std::array<double, 6> extent{xmin, ymin, zmin, xmax, ymax, zmax};
        if (!std::all_of(extent.begin(), extent.end(), [](double value) {
                return std::isfinite(value);
            })) {
            std::fprintf(stderr, "CAD prism helper: generated solid bounds are not finite.\n");
            return 2;
        }

        std::ofstream brep_file(brep_path, std::ios::binary | std::ios::trunc);
        if (!brep_file) {
            std::fprintf(stderr, "CAD prism helper: could not create BREP output file.\n");
            return 1;
        }
        BRepTools::Write(solid_shape, brep_file);
        brep_file.flush();
        if (!brep_file) {
            std::fprintf(stderr, "CAD prism helper: could not serialize the BREP shape.\n");
            return 1;
        }
        brep_file.close();
        const auto brep_size = std::filesystem::file_size(brep_path);
        if (brep_size == 0 || brep_size > 128U * 1024U * 1024U) {
            std::filesystem::remove(brep_path);
            std::fprintf(stderr, "CAD prism helper: serialized BREP size is invalid.\n");
            return 1;
        }

        std::cout << std::setprecision(17)
                  << "{\"protocol_version\":1,"
                  << "\"occt_version\":\"" << OCC_VERSION_MAJOR << "."
                  << OCC_VERSION_MINOR << "." << OCC_VERSION_MAINTENANCE << "\","
                  << "\"shape_valid\":true,"
                  << "\"solid_count\":" << solid_count << ","
                  << "\"face_count\":" << face_count << ","
                  << "\"volume_m3\":" << volume_m3 << ","
                  << "\"bounds_min_m\":[" << xmin << "," << ymin << "," << zmin << "],"
                  << "\"bounds_max_m\":[" << xmax << "," << ymax << "," << zmax << "]}"
                  << std::endl;
        return 0;
    } catch (const Standard_Failure& error) {
        std::fprintf(stderr, "CAD prism helper: Open CASCADE failure: %s\n", error.GetMessageString());
        return 2;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "CAD prism helper: %s\n", error.what());
        return 2;
    } catch (...) {
        std::fprintf(stderr, "CAD prism helper: unknown native exception.\n");
        return 2;
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 4 && std::string(argv[1]) == "--create-prism") {
        return create_prism_from_profile(argv[2], argv[3]);
    }
    if (argc == 3 && std::string(argv[1]) == "--write-test-fixture") {
        return write_test_fixture(argv[2]);
    }
    if (argc == 3 && std::string(argv[1]) == "--write-test-iges-fixture") {
        return write_test_iges_fixture(argv[2]);
    }

    std::string input_path;
    std::string source_sha256;
    for (int index = 1; index < argc; ++index) {
        const std::string argument(argv[index]);
        if (argument == "--input" && index + 1 < argc) {
            input_path = argv[++index];
        } else if (argument == "--sha256" && index + 1 < argc) {
            source_sha256 = argv[++index];
        } else {
            std::fprintf(stderr, "usage: mecha-step-xcaf-helper --input FILE --sha256 HEX\n");
            return 64;
        }
    }
    if (input_path.empty() || source_sha256.size() != 64 ||
        !std::all_of(source_sha256.begin(), source_sha256.end(), [](unsigned char value) {
            return std::isxdigit(value) != 0;
        })) {
        std::fprintf(stderr, "STEP/XCAF helper: input path and 64-character source SHA-256 are required.\n");
        return 64;
    }

    const auto actual_source_sha256 = sha256_file(input_path);
    if (!actual_source_sha256) {
        std::fprintf(stderr, "STEP/XCAF helper: could not hash the source STEP file.\n");
        return 1;
    }
    std::transform(source_sha256.begin(), source_sha256.end(), source_sha256.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    if (source_sha256 != *actual_source_sha256) {
        std::fprintf(stderr, "STEP/XCAF helper: source SHA-256 does not match the staged input.\n");
        return 65;
    }
    source_sha256 = *actual_source_sha256;

    const int wire_fd = ::dup(STDOUT_FILENO);
    if (wire_fd < 0 || ::dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        std::perror("STEP/XCAF helper: redirect stdout");
        return 3;
    }
    std::FILE* wire = ::fdopen(wire_fd, "wb");
    if (wire == nullptr) {
        std::perror("STEP/XCAF helper: open protocol stream");
        ::close(wire_fd);
        return 3;
    }

    std::string extension = std::filesystem::path(input_path).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });

    int status = 2;
    try {
        if (extension == ".step" || extension == ".stp") {
            status = run_helper(input_path, source_sha256, wire);
        } else if (extension == ".igs" || extension == ".iges") {
            status = run_iges_helper(input_path, source_sha256, wire);
        } else {
            std::fprintf(stderr, "OCCT/XCAF helper: unsupported exchange file extension %s.\\n",
                         extension.c_str());
            status = 64;
        }
    } catch (const Standard_Failure& error) {
        std::fprintf(stderr, "STEP/XCAF helper: Open CASCADE failure: %s\n", error.GetMessageString());
        status = 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "STEP/XCAF helper: %s\n", error.what());
        status = 2;
    } catch (...) {
        std::fprintf(stderr, "STEP/XCAF helper: unknown native exception.\n");
        status = 2;
    }

    std::fclose(wire);
    return status;
}
