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
#include <gp_Trsf.hxx>
#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <STEPControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <algorithm>
#include <cmath>
#include <utility>

static TopoDS_Shape* push(const TopoDS_Shape& s) { return new TopoDS_Shape(s); }
static TopoDS_Shape& ref(void* p) { return *reinterpret_cast<TopoDS_Shape*>(p); }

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
    GProp_GProps p;
    BRepGProp::VolumeProperties(ref(s), p);
    return p.Mass();
}
int occt_is_valid(void* s) { return BRepCheck_Analyzer(ref(s)).IsValid() ? 1 : 0; }

// Fillet radius r on ALL edges of the solid.
void* occt_fillet_all(void* s, double r) {
    BRepFilletAPI_MakeFillet op(ref(s));
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next())
        op.Add(r, TopoDS::Edge(ex.Current()));
    if (!op.IsDone()) return nullptr;
    return push(op.Shape());
}
// Fillet every edge parallel to z (the 4 vertical edges of a box).
void* occt_fillet_vertical(void* s, double r) {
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
    if (n == 0 || !op.IsDone()) return nullptr;
    return push(op.Shape());
}
// Chamfer the single edge (0,0,0)-(L,0,0) with distances d1,d2.
void* occt_chamfer_bottom_x(void* s, double L, double d1, double d2) {
    BRepFilletAPI_MakeChamfer op(ref(s));
    int found = 0;
    for (TopExp_Explorer ex(ref(s), TopAbs_EDGE); ex.More(); ex.Next()) {
        TopoDS_Edge e = TopoDS::Edge(ex.Current());
        auto [p0, p1] = edge_ends(e);
        bool m0 = std::fabs(p0.X()) < 1e-9 && std::fabs(p0.Y()) < 1e-9 && std::fabs(p0.Z()) < 1e-9;
        bool m1 = std::fabs(p1.X() - L) < 1e-9 && std::fabs(p1.Y()) < 1e-9 && std::fabs(p1.Z()) < 1e-9;
        if ((m0 && m1) || (m1 && m0)) {
            op.Add(d1, d2, e);
            found = 1;
        }
    }
    if (!found || !op.IsDone()) return nullptr;
    return push(op.Shape());
}
// Shell: remove the +Z face, offset inward by off.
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
    op.MakeThickSolidBySimple(ref(s), rm, -off, 1e-6);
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
    return push(op.Shape());
}

int occt_step_write(void* s, const char* path) {
    STEPControl_Writer w;
    if (w.Transfer(ref(s), STEPControl_AsIs) != IFSelect_RetDone) return 0;
    return w.Write(path) == IFSelect_RetDone ? 1 : 0;
}
void* occt_step_read(const char* path) {
    STEPControl_Reader r;
    if (r.ReadFile(path) != IFSelect_RetDone) return nullptr;
    r.TransferRoots();
    return push(r.OneShape());
}

// Mesh into flat caller buffers; returns triangle count or negative error.
// Vertices are NOT welded (one block per face); orientation honoured.
int occt_mesh(void* s, double defl, double* verts, int max_verts, int* tris, int max_tris) {
    BRepMesh_IncrementalMesh(ref(s), defl, Standard_False, 0, Standard_True);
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
}

} // extern "C"
