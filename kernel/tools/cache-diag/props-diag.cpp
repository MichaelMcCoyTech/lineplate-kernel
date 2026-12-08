// Where a part's measurements spend their time (kernel/src/import.cpp computeProps): its faces'
// surface types and B-spline spans, then the optimal box, the area and the volume integrals,
// timed exactly and from a mesh at the kernel's mesh-for-props tolerance.
//   props-diag FILE.step NAME [NAME ...]
// SPDX-License-Identifier: LGPL-2.1-only
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>

using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

static const char* typeName(GeomAbs_SurfaceType t) {
  switch (t) {
    case GeomAbs_Plane: return "plane";
    case GeomAbs_Cylinder: return "cylinder";
    case GeomAbs_Cone: return "cone";
    case GeomAbs_Sphere: return "sphere";
    case GeomAbs_Torus: return "torus";
    case GeomAbs_BezierSurface: return "bezier";
    case GeomAbs_BSplineSurface: return "bspline";
    case GeomAbs_SurfaceOfRevolution: return "revolution";
    case GeomAbs_SurfaceOfExtrusion: return "extrusion";
    case GeomAbs_OffsetSurface: return "offset";
    default: return "other";
  }
}

int main(int argc, char** argv) {
  if (argc < 3) return std::fprintf(stderr, "usage: props-diag FILE.step NAME...\n"), 2;
  std::set<std::string> want(argv + 2, argv + argc);
  occ::handle<XCAFApp_Application> app = XCAFApp_Application::GetApplication();
  occ::handle<TDocStd_Document> doc;
  app->NewDocument("MDTV-XCAF", doc);
  STEPCAFControl_Reader r;
  r.SetNameMode(true);
  auto t0 = Clock::now();
  if (r.ReadFile(argv[1]) != IFSelect_RetDone || !r.Transfer(doc)) return std::fprintf(stderr, "read failed\n"), 1;
  std::fprintf(stderr, "read and transfer %.0f ms\n", ms(t0));
  occ::handle<XCAFDoc_ShapeTool> st = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  TDF_LabelSequence labels;
  st->GetShapes(labels);
  for (int i = 1; i <= labels.Length(); ++i) {
    const TDF_Label l = labels.Value(i);
    occ::handle<TDataStd_Name> nm;
    if (!l.FindAttribute(TDataStd_Name::GetID(), nm)) continue;
    TCollection_AsciiString a(nm->Get());
    if (!want.count(a.ToCString()) || st->IsAssembly(l)) continue;
    TopoDS_Shape s = st->GetShape(l);
    std::map<std::string, std::pair<int, long long>> types;  // faces, spans
    long long spans = 0;
    int faces = 0;
    for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
      ++faces;
      BRepAdaptor_Surface ad(TopoDS::Face(ex.Current()), false);
      long long sp = 0;
      if (ad.GetType() == GeomAbs_BSplineSurface) sp = (long long)std::max(1, ad.NbUKnots() - 1) * std::max(1, ad.NbVKnots() - 1);
      auto& e = types[typeName(ad.GetType())];
      e.first++;
      e.second += sp;
      if (ad.GetType() == GeomAbs_BSplineSurface && (ad.UDegree() >= 2 || ad.VDegree() >= 2)) spans += sp;
    }
    std::printf("== %s: %d faces, heavy-rule spans %lld (mesh path when 200 < spans < 20000 and 2*spans > faces)\n", a.ToCString(), faces, spans);
    for (auto& [k, v] : types) std::printf("   %-10s %5d faces, %lld spans\n", k.c_str(), v.first, v.second);
    auto t = Clock::now();
    Bnd_Box loose;
    BRepBndLib::Add(s, loose, false);
    std::printf("   loose box %.0f ms\n", ms(t));
    t = Clock::now();
    Bnd_Box opt;
    BRepBndLib::AddOptimal(s, opt, true, false);
    std::printf("   optimal box %.0f ms\n", ms(t));
    {
      double a[6], b[6];
      loose.Get(a[0], a[1], a[2], a[3], a[4], a[5]);
      opt.Get(b[0], b[1], b[2], b[3], b[4], b[5]);
      double worst = 0;
      for (int k = 0; k < 6; ++k) worst = std::max(worst, std::abs(a[k] - b[k]));
      std::printf("   loose vs optimal: worst side %.4f mm; optimal [%.3f %.3f %.3f .. %.3f %.3f %.3f]\n", worst, b[0], b[1], b[2], b[3], b[4], b[5]);
      // per face: which faces' optimal boxes cost the time
      for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
        auto tf = Clock::now();
        Bnd_Box fb;
        BRepBndLib::AddOptimal(ex.Current(), fb, true, false);
        const double f = ms(tf);
        if (f > 50) {
          BRepAdaptor_Surface ad(TopoDS::Face(ex.Current()), false);
          std::printf("     face %s: optimal box %.0f ms, %d x %d knots, degree %d x %d\n", typeName(ad.GetType()), f,
                      ad.GetType() == GeomAbs_BSplineSurface ? ad.NbUKnots() : 0, ad.GetType() == GeomAbs_BSplineSurface ? ad.NbVKnots() : 0,
                      ad.GetType() == GeomAbs_BSplineSurface ? ad.UDegree() : 0, ad.GetType() == GeomAbs_BSplineSurface ? ad.VDegree() : 0);
        }
      }
    }
    t = Clock::now();
    GProp_GProps ap, vp;
    BRepGProp::SurfaceProperties(s, ap, false, false);
    std::printf("   exact area %.0f ms (%.3f mm2)\n", ms(t), ap.Mass());
    t = Clock::now();
    BRepGProp::VolumeProperties(s, vp, false, false, false);
    std::printf("   exact volume %.0f ms (%.3f mm3)\n", ms(t), vp.Mass());
    double x0, y0, z0, x1, y1, z1;
    loose.Get(x0, y0, z0, x1, y1, z1);
    const double d = std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
    t = Clock::now();
    BRepMesh_IncrementalMesh m(s, std::max(1e-3, d * 1e-3), false, 0.35, false);
    std::printf("   mesh at %.4f mm %.0f ms\n", std::max(1e-3, d * 1e-3), ms(t));
    t = Clock::now();
    GProp_GProps ap2, vp2;
    BRepGProp::SurfaceProperties(s, ap2, false, true);
    BRepGProp::VolumeProperties(s, vp2, false, false, true);
    std::printf("   mesh area+volume %.0f ms (%.3f mm2, %.3f mm3)\n", ms(t), ap2.Mass(), vp2.Mass());
    t = Clock::now();
    Bnd_Box mb;
    BRepBndLib::AddClose(s, mb);
    std::printf("   mesh box %.0f ms\n", ms(t));
  }
  return 0;
}
