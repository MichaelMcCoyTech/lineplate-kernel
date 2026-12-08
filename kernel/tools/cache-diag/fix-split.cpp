// Go/no-go for deferring STEP shape fixing (spikes/studio-large/RESULT.md): is "read the file with
// FixShape off, then fix each part's shape on its own" the same as an ordinary read?
//   fix-split FILE.step
// Reads FILE twice into XCAF documents with the kernel's import settings (import.cpp): A as the
// kernel does, B with the reader's shape processing off. Then, part by part (each simple shape
// label, in label order), fixes B's shape with ShapeProcess FixShape and the reader's own fix
// parameters, trying each length uncertainty the file declares, and compares it with A's shape:
// BinTools bytes, else counts, volume, area and bounding box. Also compares the documents' label
// structure, names and colours, sub-shape labels included. Prints one JSON line per file.
// SPDX-License-Identifier: LGPL-2.1-only
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BinTools.hxx>
#include <BRepTools.hxx>
#include <cstdlib>
#include <fstream>
#include <Bnd_Box.hxx>
#include <DE_ShapeFixParameters.hxx>
#include <GProp_GProps.hxx>
#include <Interface_Static.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <ShapeProcess.hxx>
#include <ShapeFix.hxx>
#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <StepBasic_LengthMeasureWithUnit.hxx>
#include <StepBasic_UncertaintyMeasureWithUnit.hxx>
#include <StepRepr_GlobalUncertaintyAssignedContext.hxx>
#include <StepGeom_GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx.hxx>
#include <TCollection_AsciiString.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XSAlgo_ShapeProcessor.hxx>
#include <XSControl_WorkSession.hxx>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using Clock = std::chrono::steady_clock;
static double msSince(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

struct Read {
  occ::handle<TDocStd_Document> doc;
  XSAlgo_ShapeProcessor::ParameterMap fixParams;
  std::vector<double> uncertainties;  // as written in the file (its own length unit)
  double readMs = 0, transferMs = 0;
};

static Read readStep(const char* path, bool fix) {
  Read out;
  XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", out.doc);
  STEPCAFControl_Reader r;
  Interface_Static::SetCVal("xstep.cascade.unit", "MM");
  r.SetColorMode(true);
  r.SetNameMode(true);
  r.SetLayerMode(false);
  r.SetPropsMode(false);
  Interface_Static::SetIVal("read.stepcaf.subshapes.name", 1);
  auto t0 = Clock::now();
  if (r.ReadFile(path) != IFSelect_RetDone) throw std::runtime_error("read failed");
  out.readMs = msSince(t0);
  DE_ShapeFixParameters fp;
  fp.FixSelfIntersectionMode = DE_ShapeFixParameters::FixMode::NotFix;
  fp.FixIntersectingEdgesMode = DE_ShapeFixParameters::FixMode::NotFix;
  fp.FixIntersectingWiresMode = DE_ShapeFixParameters::FixMode::NotFix;
  r.SetShapeFixParameters(fp);
  r.ChangeReader().SetShapeFixParameters(fp);
  if (!fix) r.ChangeReader().SetShapeProcessFlags(ShapeProcess::OperationsFlags());
  auto t1 = Clock::now();
  if (!r.Transfer(out.doc)) throw std::runtime_error("transfer failed");
  out.transferMs = msSince(t1);
  out.fixParams = r.ChangeReader().GetShapeFixParameters();
  const occ::handle<Interface_InterfaceModel> m = r.ChangeReader().WS()->Model();
  std::set<double> u;
  for (int i = 1; i <= m->NbEntities(); ++i) {
    occ::handle<StepRepr_GlobalUncertaintyAssignedContext> c = occ::down_cast<StepRepr_GlobalUncertaintyAssignedContext>(m->Value(i));
    if (c.IsNull()) {
      auto cc = occ::down_cast<StepGeom_GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx>(m->Value(i));
      if (!cc.IsNull()) c = cc->GlobalUncertaintyAssignedContext();
    }
    if (c.IsNull() || c->Uncertainty().IsNull()) continue;
    for (int k = 1; k <= c->Uncertainty()->Length(); ++k) {
      auto um = c->Uncertainty()->Value(k);
      if (!um.IsNull()) u.insert(um->ValueComponent());
    }
  }
  out.uncertainties.assign(u.begin(), u.end());
  return out;
}

static std::string nameOf(const TDF_Label& l) {
  occ::handle<TDataStd_Name> n;
  if (!l.FindAttribute(TDataStd_Name::GetID(), n)) return "";
  return TCollection_AsciiString(n->Get()).ToCString();
}

static std::string colourOf(const TDF_Label& l) {
  Quantity_Color c;
  for (XCAFDoc_ColorType t : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv})
    if (XCAFDoc_ColorTool::GetColor(l, t, c)) {
      char b[96];
      std::snprintf(b, sizeof b, "%d:%.6f,%.6f,%.6f", int(t), c.Red(), c.Green(), c.Blue());
      return b;
    }
  return "";
}

static std::string entryOf(const TDF_Label& l) {
  TCollection_AsciiString e;
  TDF_Tool::Entry(l, e);
  return e.ToCString();
}

/// Every shape label's entry, name, colour and its sub-shape labels' names and colours.
static std::map<std::string, std::string> labelFacts(const occ::handle<TDocStd_Document>& doc, std::vector<TDF_Label>& simple) {
  std::map<std::string, std::string> out;
  occ::handle<XCAFDoc_ShapeTool> st = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  NCollection_Sequence<TDF_Label> labels;
  st->GetShapes(labels);
  for (int i = 1; i <= labels.Length(); ++i) {
    const TDF_Label& l = labels.Value(i);
    std::string f = nameOf(l) + "|" + colourOf(l) + "|" + (XCAFDoc_ShapeTool::IsAssembly(l) ? "asm" : "part");
    NCollection_Sequence<TDF_Label> subs;
    XCAFDoc_ShapeTool::GetSubShapes(l, subs);
    f += "|subs " + std::to_string(subs.Length());
    for (int k = 1; k <= subs.Length(); ++k) {
      const TopoDS_Shape s = XCAFDoc_ShapeTool::GetShape(subs.Value(k));
      f += ";" + nameOf(subs.Value(k)) + "/" + colourOf(subs.Value(k)) + "/" + std::to_string(s.IsNull() ? -1 : int(s.ShapeType()));
    }
    if (XCAFDoc_ShapeTool::IsAssembly(l)) {
      NCollection_Sequence<TDF_Label> comps;
      XCAFDoc_ShapeTool::GetComponents(l, comps, false);
      for (int k = 1; k <= comps.Length(); ++k) f += ";c " + nameOf(comps.Value(k)) + "/" + colourOf(comps.Value(k));
    } else {
      simple.push_back(l);
    }
    out[entryOf(l)] = f;
  }
  return out;
}

static std::string brepBytes(const TopoDS_Shape& s) {
  std::ostringstream o;
  BinTools::Write(s, o);
  return o.str();
}

static int count(const TopoDS_Shape& s, TopAbs_ShapeEnum t) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, t, m);
  return m.Extent();
}

struct Facts {
  int solids, shells, faces, edges, vertices;
  double volume, area;
  double box[6];
};

static Facts factsOf(const TopoDS_Shape& s) {
  Facts f{count(s, TopAbs_SOLID), count(s, TopAbs_SHELL), count(s, TopAbs_FACE), count(s, TopAbs_EDGE), count(s, TopAbs_VERTEX), 0, 0, {0, 0, 0, 0, 0, 0}};
  GProp_GProps v, a;
  BRepGProp::VolumeProperties(s, v);
  BRepGProp::SurfaceProperties(s, a);
  f.volume = v.Mass();
  f.area = a.Mass();
  Bnd_Box b;
  BRepBndLib::Add(s, b, false);
  if (!b.IsVoid()) b.Get(f.box[0], f.box[1], f.box[2], f.box[3], f.box[4], f.box[5]);
  return f;
}

static int smoothEdges(const TopoDS_Shape& s) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, TopAbs_EDGE, m);
  int n = 0;
  for (int i = 1; i <= m.Extent(); ++i) if (BRep_Tool::MaxContinuity(TopoDS::Edge(m(i))) > GeomAbs_C0) ++n;
  return n;
}

static bool close(double a, double b, double rel) { return std::abs(a - b) <= rel * std::max({1.0, std::abs(a), std::abs(b)}); }

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: fix-split FILE.step\n");
    return 2;
  }
  const char* path = argv[1];
  Read A = readStep(path, true);
  Read B = readStep(path, false);
  std::vector<TDF_Label> simpleA, simpleB;
  auto la = labelFacts(A.doc, simpleA);
  auto lb = labelFacts(B.doc, simpleB);
  int labelDiffs = 0;
  std::string firstLabelDiff;
  for (auto& [e, f] : la) {
    auto it = lb.find(e);
    if (it == lb.end() || it->second != f) {
      if (!labelDiffs) firstLabelDiff = e + " A{" + f + "} B{" + (it == lb.end() ? "missing" : it->second) + "}";
      ++labelDiffs;
    }
  }
  if (lb.size() != la.size()) ++labelDiffs;

  // Candidate precisions: each declared uncertainty (the file's unit is mm in every corpus file;
  // a mismatch shows as a shape that no candidate reproduces), and OCCT's default read.precision.val.
  std::vector<double> cands;
  for (double u : B.uncertainties)
    for (double f : {1.0, 10.0, 25.4, 1000.0, 0.001}) cands.push_back(u * f);
  cands.push_back(Interface_Static::RVal("read.precision.val"));
  const double maxPrec = Interface_Static::RVal("read.maxprecision.val");

  int same = 0, sameFacts = 0, differ = 0, nulls = 0;
  double fixMs = 0, slowestMs = 0;
  std::string slowest, firstDiff;
  std::map<double, int> usedPrec;
  const size_t n = std::min(simpleA.size(), simpleB.size());
  for (size_t i = 0; i < n; ++i) {
    const TopoDS_Shape sa = XCAFDoc_ShapeTool::GetShape(simpleA[i]);
    const TopoDS_Shape sb = XCAFDoc_ShapeTool::GetShape(simpleB[i]);
    if (sa.IsNull() || sb.IsNull()) {
      ++nulls;
      continue;
    }
    const std::string want = brepBytes(sa);
    bool matched = false, factsMatched = false;
    double tookFirst = -1;
    for (double p : cands) {
      XSAlgo_ShapeProcessor::ParameterMap params = B.fixParams;
      XSAlgo_ShapeProcessor::SetParameter("FixShape.Tolerance3d", p, true, params);
      XSAlgo_ShapeProcessor::SetParameter("FixShape.MaxTolerance3d", std::max(p, maxPrec), true, params);
      XSAlgo_ShapeProcessor proc(params);
      ShapeProcess::OperationsFlags flags;
      flags.set(ShapeProcess::Operation::FixShape);
      auto t = Clock::now();
      const TopoDS_Shape fixed = proc.ProcessShape(sb, flags, Message_ProgressRange());
      if (std::getenv("FIXSPLIT_SMOOTH") && std::atoi(std::getenv("FIXSPLIT_SMOOTH")) == int(i))
        std::fprintf(stderr, "smooth edges: A %d, B unfixed %d, B fixed %d\n", smoothEdges(sa), smoothEdges(sb), smoothEdges(fixed));
      // The reader marks smooth edges on its results after fixing (XSControl_TransferReader::ShapeResult).
      if (const double tolang = Interface_Static::RVal("read.encoderegularity.angle"); tolang > 0) {
        ShapeFix::EncodeRegularity(fixed, tolang);
        if (std::getenv("FIXSPLIT_SMOOTH") && std::atoi(std::getenv("FIXSPLIT_SMOOTH")) == int(i)) std::fprintf(stderr, "after encode (tolang %g): %d\n", tolang, smoothEdges(fixed));
      }
      const double ms = msSince(t);
      if (tookFirst < 0) {
        tookFirst = ms;
        fixMs += ms;
        if (ms > slowestMs) {
          slowestMs = ms;
          slowest = nameOf(simpleB[i]);
        }
      }
      if (const char* dump = std::getenv("FIXSPLIT_DUMP"); dump && std::atoi(dump) == int(i)) {
        std::ofstream fa(std::string(std::getenv("FIXSPLIT_DIR")) + "/a.brep"), fb(std::string(std::getenv("FIXSPLIT_DIR")) + "/b.brep");
        BRepTools::Write(sa, fa);
        BRepTools::Write(fixed, fb);
      }
      if (brepBytes(fixed) == want) {
        matched = true;
        usedPrec[p]++;
        break;
      }
      const Facts fa = factsOf(sa), fb = factsOf(fixed);
      bool ok = fa.solids == fb.solids && fa.shells == fb.shells && fa.faces == fb.faces && fa.edges == fb.edges && fa.vertices == fb.vertices &&
                close(fa.volume, fb.volume, 1e-9) && close(fa.area, fb.area, 1e-9);
      for (int k = 0; k < 6 && ok; ++k) ok = close(fa.box[k], fb.box[k], 1e-9);
      if (ok) {
        factsMatched = true;
        usedPrec[p]++;
        break;
      }
    }
    if (matched) ++same;
    else if (factsMatched) ++sameFacts;
    else {
      if (!differ) {
        const Facts fa = factsOf(sa), fb = factsOf(sb);
        char b[400];
        std::snprintf(b, sizeof b, "%s: A solids %d shells %d faces %d edges %d vol %.9g; unfixed B solids %d shells %d faces %d edges %d vol %.9g",
                      nameOf(simpleA[i]).c_str(), fa.solids, fa.shells, fa.faces, fa.edges, fa.volume, fb.solids, fb.shells, fb.faces, fb.edges, fb.volume);
        firstDiff = b;
      }
      ++differ;
    }
  }
  std::string precs;
  for (auto& [p, c] : usedPrec) precs += (precs.empty() ? "" : ",") + std::to_string(p) + ":" + std::to_string(c);
  std::string unc;
  for (double u : B.uncertainties) unc += (unc.empty() ? "" : ",") + std::to_string(u);
  std::printf(
      "{\"file\":\"%s\",\"transferA_ms\":%.0f,\"transferB_ms\":%.0f,\"labels\":%zu,\"labelDiffs\":%d,\"parts\":%zu,\"partsB\":%zu,\"sameBytes\":%d,\"sameFacts\":%d,\"differ\":%d,\"nulls\":%d,"
      "\"fixMs\":%.0f,\"slowestFixMs\":%.0f,\"slowest\":\"%s\",\"uncertainties\":\"%s\",\"precisionsUsed\":\"%s\",\"firstLabelDiff\":\"%s\",\"firstDiff\":\"%s\"}\n",
      path, A.transferMs, B.transferMs, la.size(), labelDiffs, simpleA.size(), simpleB.size(), same, sameFacts, differ, nulls, fixMs, slowestMs, slowest.c_str(), unc.c_str(),
      precs.c_str(), firstLabelDiff.substr(0, 300).c_str(), firstDiff.c_str());
  return 0;
}
