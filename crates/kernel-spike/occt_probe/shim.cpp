// M8 kernel spike — OCCT FFI shim probe (throwaway).
// Thin extern "C" surface over Ubuntu's OCCT 7.6.3 shared libs; exists to
// measure what an OCCT-over-FFI path delivers (fillet/chamfer/shell/loft/STEP).
// Build: see run.sh in this directory.

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <gp_Pln.hxx>
#include <gp_Ax3.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Face.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_DataMapOfShapeListOfShape.hxx>
#include <gp_Trsf.hxx>
#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <STEPControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <TDF_Label.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDataStd_Name.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TCollection_AsciiString.hxx>
#include <Standard_Failure.hxx>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <utility>

static TopoDS_Shape* push(const TopoDS_Shape& s) { return new TopoDS_Shape(s); }
static TopoDS_Shape& ref(void* p) { return *reinterpret_cast<TopoDS_Shape*>(p); }

// Last OCCT exception text (rung 2c reporting: fillet failures surface as
// Standard_Failure subclasses; nullptr + IsDone()==false is NOT enough).
static std::string g_err;
static void clear_err() { g_err.clear(); }
#define OCCT_TRY try {
#define OCCT_CATCH(ret)                     \
    }                                       \
    catch (const Standard_Failure& e) {     \
        g_err = e.GetMessageString() ? e.GetMessageString() : "(no message)"; \
        return ret;                         \
    }                                       \
    catch (const std::exception& e) {       \
        g_err = std::string("std: ") + e.what(); \
        return ret;                         \
    }

static std::pair<gp_Pnt, gp_Pnt> edge_ends(const TopoDS_Edge& e) {
    TopoDS_Vertex v0, v1;
    TopExp::Vertices(e, v0, v1);
    return {BRep_Tool::Pnt(v0), BRep_Tool::Pnt(v1)};
}

extern "C" {

void* occt_box(double x, double y, double z) {
    return push(BRepPrimAPI_MakeBox(x, y, z).Shape());
}
void* occt_cyl(double r, double h) {
    return push(BRepPrimAPI_MakeCylinder(r, h).Shape());
}
void* occt_cyl_at(double cx, double cy, double z0, double r, double h) {
    return push(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(cx, cy, z0), gp_Dir(0, 0, 1)), r, h).Shape());
}
void* occt_cut(void* a, void* b) {
    BRepAlgoAPI_Cut op(ref(a), ref(b));
    if (!op.IsDone()) return nullptr;
    return push(op.Shape());
}
void* occt_fuse(void* a, void* b) {
    BRepAlgoAPI_Fuse op(ref(a), ref(b));
    if (!op.IsDone()) return nullptr;
    return push(op.Shape());
}
void* occt_common(void* a, void* b) {
    BRepAlgoAPI_Common op(ref(a), ref(b));
    if (!op.IsDone()) return nullptr;
    return push(op.Shape());
}
void* occt_rotz(void* s, double rad) {
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), rad);
    return push(BRepBuilderAPI_Transform(ref(s), t).Shape());
}

double occt_volume(void* s) {
    clear_err();
    OCCT_TRY
    GProp_GProps p;
    BRepGProp::VolumeProperties(ref(s), p);
    return p.Mass();
    OCCT_CATCH(-1.0)
}
int occt_is_valid(void* s) {
    clear_err();
    OCCT_TRY
    return BRepCheck_Analyzer(ref(s)).IsValid() ? 1 : 0;
    OCCT_CATCH(-1)
}

// Fillet radius r on ALL edges of the solid.
void* occt_fillet_all(void* s, double r) {
    clear_err();
    OCCT_TRY
    BRepFilletAPI_MakeFillet op(ref(s));
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next())
        op.Add(r, TopoDS::Edge(ex.Current()));
    op.Build();
    if (!op.IsDone()) return nullptr;
    return push(op.Shape());
    OCCT_CATCH(nullptr)
}
// Fillet every edge parallel to z (the 4 vertical edges of a box).
void* occt_fillet_vertical(void* s, double r) {
    clear_err();
    OCCT_TRY
    BRepFilletAPI_MakeFillet op(ref(s));
    int n = 0;
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next()) {
        TopoDS_Edge e = TopoDS::Edge(ex.Current());
        auto [p0, p1] = edge_ends(e);
        if (std::fabs(p0.X() - p1.X()) < 1e-9 && std::fabs(p0.Y() - p1.Y()) < 1e-9) {
            op.Add(r, e);
            ++n;
        }
    }
    op.Build();
    if (n == 0 || !op.IsDone()) return nullptr;
    return push(op.Shape());
    OCCT_CATCH(nullptr)
}
// THE M9 DECIDING OP: fillet the CLOSED chain of edges lying in the top
// plane z=zmax (mixed-direction rim chain — truck's admitted gap).
void* occt_fillet_top_rim(void* s, double r) {
    clear_err();
    OCCT_TRY
    double zmax = -1e30;
    for (TopExp_Explorer exV(ref(s), TopAbs_VERTEX); exV.More(); exV.Next())
        zmax = std::max(zmax, BRep_Tool::Pnt(TopoDS::Vertex(exV.Current())).Z());
    BRepFilletAPI_MakeFillet op(ref(s));
    int n = 0;
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next()) {
        TopoDS_Edge e = TopoDS::Edge(ex.Current());
        auto [p0, p1] = edge_ends(e);
        if (std::fabs(p0.Z() - zmax) < 1e-9 && std::fabs(p1.Z() - zmax) < 1e-9) {
            op.Add(r, e);
            ++n;
        }
    }
    op.Build();
    if (n == 0 || !op.IsDone()) return nullptr;
    return push(op.Shape());
    OCCT_CATCH(nullptr)
}
// Chamfer the closed top-rim chain (both distances d).
void* occt_chamfer_top_rim(void* s, double d) {
    clear_err();
    OCCT_TRY
    double zmax = -1e30;
    for (TopExp_Explorer exV(ref(s), TopAbs_VERTEX); exV.More(); exV.Next())
        zmax = std::max(zmax, BRep_Tool::Pnt(TopoDS::Vertex(exV.Current())).Z());
    BRepFilletAPI_MakeChamfer op(ref(s));
    int n = 0;
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next()) {
        TopoDS_Edge e = TopoDS::Edge(ex.Current());
        auto [p0, p1] = edge_ends(e);
        if (std::fabs(p0.Z() - zmax) < 1e-9 && std::fabs(p1.Z() - zmax) < 1e-9) {
            op.Add(d, e);
            ++n;
        }
    }
    op.Build();
    if (n == 0 || !op.IsDone()) return nullptr;
    return push(op.Shape());
    OCCT_CATCH(nullptr)
}
const char* occt_last_error() { return g_err.empty() ? "" : g_err.c_str(); }
// Chamfer the single edge (0,0,0)-(L,0,0) with distances d1,d2.
// 7.6.3 LAW: MakeChamfer::Add has NO (d1,d2,edge) overload — two-distance
// needs a reference FACE: Add(d1,d2,edge,face) (face measured from d1).
void* occt_chamfer_bottom_x(void* s, double L, double d1, double d2) {
    clear_err();
    OCCT_TRY
    BRepFilletAPI_MakeChamfer op(ref(s));
    TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
    TopExp::MapShapesAndAncestors(ref(s), TopAbs_EDGE, TopAbs_FACE, edge_faces);
    int found = 0;
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next()) {
        TopoDS_Edge e = TopoDS::Edge(ex.Current());
        auto [p0, p1] = edge_ends(e);
        bool m0 = std::fabs(p0.X()) < 1e-9 && std::fabs(p0.Y()) < 1e-9 && std::fabs(p0.Z()) < 1e-9;
        bool m1 = std::fabs(p1.X() - L) < 1e-9 && std::fabs(p1.Y()) < 1e-9 && std::fabs(p1.Z()) < 1e-9;
        if ((m0 && m1) || (m1 && m0)) {
            op.Add(d1, d2, e, TopoDS::Face(edge_faces.FindFromKey(e).First()));
            found = 1;
        }
    }
    if (!found || !op.IsDone()) return nullptr;
    return push(op.Shape());
    OCCT_CATCH(nullptr)
}
// Shell: remove the +Z face, offset inward by off.
// 7.6.3 LAW: MakeThickSolidBySimple takes (shape, offset) only — the
// open-face (removal-list) variant is MakeThickSolidByJoin.
void* occt_shell_top_off(void* s, double off) {
    TopoDS_Face top;
    double zmax = -1e30;
    for (TopExp_Explorer ex(ref(s), TopAbs_FACE); ex.More(); ex.Next()) {
        TopoDS_Face f = TopoDS::Face(ex.Current());
        GProp_GProps p;
        BRepGProp::SurfaceProperties(f, p);
        double z = p.CentreOfMass().Z();
        if (z > zmax) {
            zmax = z;
            top = f;
        }
    }
    TopTools_ListOfShape rm;
    rm.Append(top);
    BRepOffsetAPI_MakeThickSolid op;
    op.MakeThickSolidByJoin(ref(s), rm, -off, 1e-6, BRepOffset_Skin,
                            Standard_False, Standard_True, GeomAbs_Arc);
    if (!op.IsDone()) return nullptr;
    return push(op.Shape());
}
// Loft through two rectangles (half-widths h0 at z0, h1 at z1).
void* occt_loft_rect(double h0, double z0, double h1, double z1, int ruled) {
    BRepBuilderAPI_MakePolygon p0, p1;
    p0.Add(gp_Pnt(-h0, -h0, z0)); p0.Add(gp_Pnt(h0, -h0, z0));
    p0.Add(gp_Pnt(h0, h0, z0));   p0.Add(gp_Pnt(-h0, h0, z0)); p0.Close();
    p1.Add(gp_Pnt(-h1, -h1, z1)); p1.Add(gp_Pnt(h1, -h1, z1));
    p1.Add(gp_Pnt(h1, h1, z1));   p1.Add(gp_Pnt(-h1, h1, z1)); p1.Close();
    BRepOffsetAPI_ThruSections op(Standard_False, ruled ? Standard_True : Standard_False, 1e-5);
    op.AddWire(p0.Wire());
    op.AddWire(p1.Wire());
    op.Build();
    if (!op.IsDone()) return nullptr;
    // 7.6.3 LAW (measured): ThruSections builds LATERAL faces only — an open
    // shell makes BRepGProp::VolumeProperties meaningless (identical-square
    // "prism" lofted to 2/3 of true). Cap both wire planes, sew, solidify.
    // (7.6.3 exposes the built lateral shell as Shape(), not Shell().)
    TopoDS_Shell lateral = TopoDS::Shell(op.Shape());
    BRepBuilderAPI_MakeFace cap0(gp_Pln(gp_Ax3(gp_Pnt(0, 0, z0), gp_Dir(0, 0, 1))), p0.Wire());
    BRepBuilderAPI_MakeFace cap1(gp_Pln(gp_Ax3(gp_Pnt(0, 0, z1), gp_Dir(0, 0, 1))), p1.Wire());
    if (!cap0.IsDone() || !cap1.IsDone()) return nullptr;
    BRepBuilderAPI_Sewing sew(1e-5);
    sew.Add(lateral);
    sew.Add(cap0.Face());
    sew.Add(cap1.Face());
    sew.Perform();
    TopoDS_Shape sewed = sew.SewedShape();
    if (sewed.ShapeType() != TopAbs_SHELL) return nullptr;
    BRepBuilderAPI_MakeSolid solid(TopoDS::Shell(sewed));
    if (!solid.IsDone()) return nullptr;
    return push(solid.Shape());
}

int occt_step_write(void* s, const char* path) {
    clear_err();
    OCCT_TRY
    STEPControl_Writer w;
    if (w.Transfer(ref(s), STEPControl_AsIs) != IFSelect_RetDone) return 0;
    return w.Write(path) == IFSelect_RetDone ? 1 : 0;
    OCCT_CATCH(-1)
}
void* occt_step_read(const char* path) {
    clear_err();
    OCCT_TRY
    STEPControl_Reader r;
    if (r.ReadFile(path) != IFSelect_RetDone) return nullptr;
    r.TransferRoots();
    return push(r.OneShape());
    OCCT_CATCH(nullptr)
}

// --- STEP WITH NAMES (M9 rung 5): XCAF (label) route, the way real STEP
// product/feature names live. Returns 0/1.
int occt_step_write_named(void* s, const char* name, const char* path) {
    clear_err();
    OCCT_TRY
    Handle(TDocStd_Document) doc = new TDocStd_Document("mdt");
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    TDF_Label lab = shapeTool->AddShape(ref(s));
    TDataStd_Name::Set(lab, TCollection_ExtendedString(name));
    STEPCAFControl_Writer w; // default AP203 carries PRODUCT names; 7.6.3 has no SetSchema here
    if (w.Transfer(doc, STEPControl_AsIs) != IFSelect_RetDone) return 0;
    return w.Write(path) == IFSelect_RetDone ? 1 : 0;
    OCCT_CATCH(-1)
}
// Read a STEP file into an XCAF document; return (a) shape of the first
// NAMED label in (shape_out) and (b) every TDataStd_Name found, ';'-joined.
// 7.6.3 LAW: STEPCAFControl_Reader has NO OneShape()/ReturnDocument() —
// you Transfer() into your OWN Handle(TDocStd_Document) and read labels.
// Attribute lookup is label.FindAttribute(TDataStd_Name::GetID(), attr).
int occt_step_read_named(const char* path, void** shape_out, char* names_buf, int names_cap) {
    clear_err();
    OCCT_TRY
    STEPCAFControl_Reader r;
    if (r.ReadFile(path) != IFSelect_RetDone) return -1;
    Handle(TDocStd_Document) doc = new TDocStd_Document("mdt");
    if (!r.Transfer(doc)) return -1;
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    std::string names;
    int count = 0;
    TopoDS_Shape first;
    std::function<void(const TDF_Label&)> walk = [&](const TDF_Label& l) {
        Handle(TDataStd_Name) n;
        if (!l.IsNull() && l.FindAttribute(TDataStd_Name::GetID(), n)) {
            TCollection_AsciiString a(n->Get());
            if (!names.empty()) names += "; ";
            names += a.ToCString();
            ++count;
            if (first.IsNull()) shapeTool->GetShape(l, first);
        }
        for (TDF_ChildIterator it(l); it.More(); it.Next()) walk(it.Value());
    };
    for (TDF_ChildIterator it(doc->Main()); it.More(); it.Next()) walk(it.Value());
    if (!first.IsNull()) *shape_out = push(first);
    strncpy(names_buf, names.c_str(), names_cap - 1);
    names_buf[names_cap - 1] = 0;
    return count;
    OCCT_CATCH(-1)
}

// Mesh into flat caller buffers; returns triangle count or negative error.
// Vertices are NOT welded (one block per face); orientation honoured.
int occt_mesh(void* s, double defl, double* verts, int max_verts, int* tris, int max_tris) {
    clear_err();
    OCCT_TRY
    // 7.6.3 LAW (header-verified): ctor is (shape, theLinDeflection,
    // isRelative=FALSE, theAngDeflection=0.5, isInParallel). Passing 0.0
    // EXPLICITLY as theAngDeflection is what initParameters rejects
    // ("invalid parameter value", mesh rc=-9) — omit it and take the default.
    BRepMesh_IncrementalMesh(ref(s), std::fabs(defl), Standard_False, 0.5, Standard_True);
    int nv = 0, nt = 0;
    for (TopExp_Explorer exF(ref(s), TopAbs_FACE); exF.More(); exF.Next()) {
        TopoDS_Face face = TopoDS::Face(exF.Current());
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull()) return -2;
        int nb = tri->NbTriangles();
        int nbNodes = tri->NbNodes();
        if (nv + 3 * nbNodes > max_verts || nt + 3 * nb > max_tris) return -3;
        gp_Trsf T = loc.Transformation();
        int base = nv / 3;
        for (int i = 1; i <= nbNodes; ++i) {
            gp_Pnt p = tri->Node(i).Transformed(T);
            verts[nv++] = p.X(); verts[nv++] = p.Y(); verts[nv++] = p.Z();
        }
        int rev = face.Orientation() == TopAbs_REVERSED;
        for (int t = 1; t <= nb; ++t) {
            int a, b, c;
            tri->Triangle(t).Get(a, b, c);
            if (rev) std::swap(b, c);
            tris[nt++] = base + a - 1;
            tris[nt++] = base + b - 1;
            tris[nt++] = base + c - 1;
        }
    }
    return nt / 3;
    OCCT_CATCH(-9)
}

} // extern "C"
