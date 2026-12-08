// "import": a CAD file -> the assembly tree and per-shape properties (protocol.ts ImportResult).
//
// Behaviour matches the reference kernel (kernel/reference/refkernel.py, do_import):
// ids, names, colours, units, warnings and every number. STEP, IGES (OCCT's TKDEIGES, since
// kernel 1.3) and BRep are read.
// SPDX-License-Identifier: LGPL-2.1-only
#include "session.hpp"

#include <cstdio>
#include <fstream>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <DE_ShapeFixParameters.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESData_GlobalSection.hxx>
#include <IGESData_IGESModel.hxx>
#include <Interface_Static.hxx>
#include <NCollection_IndexedMap.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <Standard_Failure.hxx>
#include <TCollection_AsciiString.hxx>
#include <TDF_Label.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopAbs.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <istream>
#include <mutex>
#include <set>
#include <streambuf>
#include <thread>
#include <unordered_map>

namespace cadoc {
namespace {

std::string unitName(std::string u) {
  // strip + lower, then the reference kernel's exact table
  auto notSpace = [](unsigned char c) { return !std::isspace(c); };
  u.erase(u.begin(), std::find_if(u.begin(), u.end(), notSpace));
  u.erase(std::find_if(u.rbegin(), u.rend(), notSpace).base(), u.end());
  std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  static const std::map<std::string, std::string> names = {
      {"millimetre", "mm"}, {"millimeter", "mm"}, {"mm", "mm"}, {"centimetre", "cm"}, {"centimeter", "cm"},
      {"cm", "cm"},         {"metre", "m"},       {"meter", "m"}, {"m", "m"},           {"inch", "in"},
      {"in", "in"},         {"foot", "ft"},       {"feet", "ft"}, {"ft", "ft"}};
  auto it = names.find(u);
  return it == names.end() ? "unknown" : it->second;
}

/// The label's name, or "" if it has none. STEPCAF's invented "=>[0:1:1:18]" is not a name.
std::string labelName(const TDF_Label& l) {
  if (l.IsNull() || !l.IsAttribute(TDataStd_Name::GetID())) return "";
  occ::handle<TDataStd_Name> n;
  if (!l.FindAttribute(TDataStd_Name::GetID(), n)) return "";
  TCollection_AsciiString s(n->Get());  // UTF-8
  std::string out = s.ToCString();
  if (out.rfind("=>[", 0) == 0) return "";
  return out;
}

double round6(double x) { return std::round(x * 1e6) / 1e6; }

bool labelColor(const TDF_Label& l, double rgb[3]) {
  if (l.IsNull()) return false;
  Quantity_Color c;
  for (XCAFDoc_ColorType t : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv}) {
    if (XCAFDoc_ColorTool::GetColor(l, t, c)) {
      // The file's numbers, unconverted (STEP stores plain RGB; treated as sRGB).
      rgb[0] = round6(c.Red());
      rgb[1] = round6(c.Green());
      rgb[2] = round6(c.Blue());
      return true;
    }
  }
  return false;
}

int countOf(const TopoDS_Shape& s, TopAbs_ShapeEnum t) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, t, m);
  return m.Extent();
}

bool hasSolid(const TopoDS_Shape& s) { return TopExp_Explorer(s, TopAbs_SOLID).More(); }

std::string escapeSegment(const std::string& name) {
  std::string out;
  for (char c : name) {
    if (c == '%') out += "%25";
    else if (c == '/') out += "%2F";
    else out += c;
  }
  return out;
}

struct Props {
  double volume = 0, area = 0, centroid[3] = {0, 0, 0}, moments[3] = {0, 0, 0};
};

/// volume, area, centroid, principal moments (ascending, unit density, about the centroid).
Props shapeProps(const TopoDS_Shape& shape, bool fromMesh) {
  Props p;
  GProp_GProps areaP, volP;
  BRepGProp::SurfaceProperties(shape, areaP, false, fromMesh);
  p.area = std::abs(areaP.Mass());
  BRepGProp::VolumeProperties(shape, volP, false, false, fromMesh);
  double volume = volP.Mass();
  GProp_GProps* use = &volP;
  if (!hasSolid(shape) || std::abs(volume) < 1e-12) {
    volume = 0;  // no solid: centroid and moments of the surface instead
    use = &areaP;
  }
  p.volume = std::abs(volume);
  if (std::abs(use->Mass()) < 1e-15) return p;
  gp_Pnt c = use->CentreOfMass();
  p.centroid[0] = c.X();
  p.centroid[1] = c.Y();
  p.centroid[2] = c.Z();
  double i1, i2, i3;
  use->PrincipalProperties().Moments(i1, i2, i3);
  double m[3] = {std::abs(i1), std::abs(i2), std::abs(i3)};
  std::sort(m, m + 3);
  std::copy(m, m + 3, p.moments);
  return p;
}

/// One distinct shape found by the tree walk. Its properties (counts, optimal bbox, mass
/// properties) are computed after the walk, independently per shape, so the native build can
/// spread them over threads; ShapeInfo and the warnings are then written in ShapeId order,
/// exactly as a sequential walk writes them.
struct Pending {
  std::string name;
  bool hasColor = false;
  double rgb[3] = {0, 0, 0};
  // Computed by computeProps():
  int faces = 0, edges = 0;
  bool bboxOk = false, solid = false;
  /// The optimal box was left to shapeBoxPart (shapeProps skipBox): bb is zero and bboxOk unknown.
  bool boxSkipped = false;
  Box3 bb{{0, 0, 0}, {0, 0, 0}};
  Props p;
  double countMs = 0, bboxMs = 0, propsMs = 0;
};

struct ImportCtx {
  occ::handle<XCAFDoc_ShapeTool> st;
  std::vector<std::string> warnings;
  std::unordered_map<std::string, std::string> shapeOfEntry;  // label entry -> ShapeId
  std::vector<std::unique_ptr<ShapeRec>> recs;
  std::vector<Pending> pending;  // parallel to recs
  double nameColorMs = 0;
};

/// Whether measuring this shape exactly would take seconds: the integration and the optimal box
/// sample every knot span of every freeform surface, so a screw with its thread modelled (a few
/// faces, hundreds of spans) costs more than a whole housing. A large part with few of them is measured exactly. A huge grid (a terrain, a scan) is
/// left to the exact way: meshing it costs far more.
bool freeformHeavy(const TopoDS_Shape& shape) {
  long long spans = 0, faces = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    ++faces;
    BRepAdaptor_Surface a(TopoDS::Face(ex.Current()), false);
    if (a.GetType() != GeomAbs_BSplineSurface || (a.UDegree() < 2 && a.VDegree() < 2)) continue;
    spans += (long long)std::max(1, a.NbUKnots() - 1) * std::max(1, a.NbVKnots() - 1);
  }
  return spans > 200 && spans < 20000 && 2 * spans > faces;
}

/// The mesh a heavy shape is measured from: fine enough that its box and volume are within about
/// a thousandth. False if it couldn't be meshed throughout.
bool meshForProps(ShapeRec& rec) {
  Box3 loose;
  if (!bboxOf(rec.shape, false, loose)) return false;
  const double d = std::sqrt(std::pow(loose.hi[0] - loose.lo[0], 2) + std::pow(loose.hi[1] - loose.lo[1], 2) + std::pow(loose.hi[2] - loose.lo[2], 2));
  ensureMesh(rec, std::max(1e-3, d * 1e-3), 0.35);
  TopLoc_Location loc;
  for (TopExp_Explorer ex(rec.shape, TopAbs_FACE); ex.More(); ex.Next())
    if (BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc).IsNull()) return false;
  return true;
}

/// What a face's optimal box roughly costs: its B-spline knot spans (the box samples each), else 1.
/// Only balances the parts of shapeBoxPart; the box is the same however the faces are shared out.
static long long faceBoxWeight(const TopoDS_Face& f) {
  BRepAdaptor_Surface a(f, false);
  if (a.GetType() != GeomAbs_BSplineSurface) return 1;
  return 1 + (long long)std::max(1, a.NbUKnots() - 1) * std::max(1, a.NbVKnots() - 1);
}

/// Part `part` of `parts` of a shape's optimal box (BRepBndLib::AddOptimal without triangulation or
/// tolerances, as bboxOf). AddOptimal makes each face's box on its own and takes their min and max,
/// then adds the edges outside faces and the vertices outside edges, so the box of every face in a
/// part, and of those edges and vertices in part 0, gives the whole box when the parts' boxes are
/// combined by min and max: bit for bit, in any order. The faces are dealt out heaviest first to the
/// lightest part (faceBoxWeight), the same way in every kernel. False if the part's box is void.
bool boxPart(const TopoDS_Shape& shape, int part, int parts, Box3& out) {
  std::vector<TopoDS_Face> faces;
  std::vector<long long> weight;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    faces.push_back(TopoDS::Face(ex.Current()));
    weight.push_back(faceBoxWeight(faces.back()));
  }
  std::vector<size_t> order(faces.size());
  for (size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return weight[a] > weight[b]; });
  std::vector<long long> load((size_t)parts, 0);
  Bnd_Box box;
  for (size_t i : order) {
    size_t best = 0;
    for (size_t k = 1; k < load.size(); ++k)
      if (load[k] < load[best]) best = k;
    load[best] += weight[i];
    if ((int)best == part) BRepBndLib::AddOptimal(faces[i], box, false, false);
  }
  if (part == 0) {
    BRep_Builder b;
    TopoDS_Compound rest;
    b.MakeCompound(rest);
    bool any = false;
    for (TopExp_Explorer ex(shape, TopAbs_EDGE, TopAbs_FACE); ex.More(); ex.Next(), any = true) b.Add(rest, ex.Current());
    for (TopExp_Explorer ex(shape, TopAbs_VERTEX, TopAbs_EDGE); ex.More(); ex.Next(), any = true) b.Add(rest, ex.Current());
    if (any) BRepBndLib::AddOptimal(rest, box, false, false);
  }
  if (box.IsVoid()) return false;
  box.Get(out.lo[0], out.lo[1], out.lo[2], out.hi[0], out.hi[1], out.hi[2]);
  return true;
}

void computeProps(ShapeRec& rec, Pending& q, bool skipBox = false) {
  auto t0 = Clock::now();
  q.faces = countOf(rec.shape, TopAbs_FACE);
  q.edges = countOf(rec.shape, TopAbs_EDGE);
  q.solid = hasSolid(rec.shape);
  auto t1 = Clock::now();
  const bool fromMesh = q.faces > 0 && freeformHeavy(rec.shape) && meshForProps(rec);
  if (!fromMesh && skipBox) {
    // Measured in parts by shapeBoxPart; the "is empty" warning comes with the parts' union.
    q.boxSkipped = true;
    q.bboxOk = true;
  } else if (fromMesh) {
    // The mesh's own box, without the faces' tolerances added to it.
    Bnd_Box box;
    BRepBndLib::AddClose(rec.shape, box);
    q.bboxOk = !box.IsVoid();
    if (q.bboxOk) box.Get(q.bb.lo[0], q.bb.lo[1], q.bb.lo[2], q.bb.hi[0], q.bb.hi[1], q.bb.hi[2]);
  } else {
    q.bboxOk = bboxOf(rec.shape, true, q.bb);
  }
  if (!q.bboxOk || q.boxSkipped) q.bb = Box3{{0, 0, 0}, {0, 0, 0}};
  auto t2 = Clock::now();
  q.p = shapeProps(rec.shape, fromMesh);
  q.countMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
  q.bboxMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
  q.propsMs = msSince(t2);
}

/// Threads for the per-shape properties: CADOC_IMPORT_THREADS, else the hardware's, at most 8.
/// The WASM build is single-threaded.
int propThreads(size_t shapes) {
#ifdef __EMSCRIPTEN__
  (void)shapes;
  return 1;
#else
  int n = 0;
  if (const char* e = std::getenv("CADOC_IMPORT_THREADS")) n = std::atoi(e);
  if (n <= 0) n = std::min(8, int(std::thread::hardware_concurrency()));
  return std::max(1, std::min(n, int(shapes)));
#endif
}

void computeAllProps(ImportCtx& ctx, int threads) {
  const size_t n = ctx.recs.size();
  if (threads <= 1) {
    for (size_t i = 0; i < n; ++i) computeProps(*ctx.recs[i], ctx.pending[i]);
    return;
  }
#ifndef __EMSCRIPTEN__
  // Largest shapes first (by face count from a cheap count), so no thread ends with a giant.
  std::vector<size_t> order(n);
  std::vector<int> weight(n);
  for (size_t i = 0; i < n; ++i) {
    order[i] = i;
    int f = 0;
    for (TopExp_Explorer ex(ctx.recs[i]->shape, TopAbs_FACE); ex.More(); ex.Next()) ++f;
    weight[i] = f;
  }
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return weight[a] > weight[b]; });
  std::atomic<size_t> next{0};
  std::exception_ptr failure;
  std::mutex failMu;
  auto work = [&]() {
    for (size_t k; (k = next.fetch_add(1)) < n;) {
      const size_t i = order[k];
      try {
        computeProps(*ctx.recs[i], ctx.pending[i]);
      } catch (...) {
        std::lock_guard<std::mutex> g(failMu);
        if (!failure) failure = std::current_exception();
      }
    }
  };
  std::vector<std::thread> pool;
  for (int t = 0; t < threads; ++t) pool.emplace_back(work);
  for (auto& t : pool) t.join();
  if (failure) std::rethrow_exception(failure);
#endif
}

/// The warnings the import gives for one shape once it is measured, in this order.
void shapeWarnings(const std::string& sid, const Pending& q, std::vector<std::string>& out) {
  if (!q.bboxOk) out.push_back("shape " + sid + " (" + q.name + ") is empty");
  if (!q.solid && q.faces > 0)
    out.push_back("shape " + sid + " (" + q.name + ") has faces but no solid; volume reported as 0");
  else if (q.faces == 0)
    out.push_back("shape " + sid + " (" + q.name +
                  ") has no faces (wireframe or empty); hlr and sweep obstacles skip it, clearance and "
                  "sweep-as-moving reject it");
}

/// ShapeInfo's measured fields, from bbox to centroid, in ShapeInfo's key order.
void writeMeasured(json::Writer& w, const Pending& q) {
  const Box3& bb = q.bb;
  const Props& p = q.p;
  w.key("bbox").beginObject();
  w.key("min").beginArray().num(bb.lo[0]).num(bb.lo[1]).num(bb.lo[2]).endArray();
  w.key("max").beginArray().num(bb.hi[0]).num(bb.hi[1]).num(bb.hi[2]).endArray();
  w.endObject();
  w.key("faceCount").integer(q.faces);
  w.key("edgeCount").integer(q.edges);
  w.key("volume").num(p.volume);
  w.key("area").num(p.area);
  w.key("principalMoments").beginArray().num(p.moments[0]).num(p.moments[1]).num(p.moments[2]).endArray();
  w.key("centroid").beginArray().num(p.centroid[0]).num(p.centroid[1]).num(p.centroid[2]).endArray();
}

double diagOf(const Box3& bb) {
  return std::sqrt(std::pow(bb.hi[0] - bb.lo[0], 2) + std::pow(bb.hi[1] - bb.lo[1], 2) + std::pow(bb.hi[2] - bb.lo[2], 2));
}

/// ShapeInfo JSON and warnings for every shape, in ShapeId order (after computeAllProps).
/// `deferred`: the shapes were only counted (deferProps); their measured fields are zero, and
/// their warnings come with their measurements (shapeProps).
void finishShapes(ImportCtx& ctx, json::Writer& w, bool deferred) {
  w.beginArray();
  for (size_t i = 0; i < ctx.recs.size(); ++i) {
    ShapeRec& rec = *ctx.recs[i];
    const Pending& q = ctx.pending[i];
    const std::string& sid = rec.id;
    if (!deferred) shapeWarnings(sid, q, ctx.warnings);
    w.beginObject();
    w.key("shapeId").str(sid);
    w.key("name").str(q.name);
    writeMeasured(w, q);
    if (q.hasColor) w.key("color").beginArray().num(q.rgb[0]).num(q.rgb[1]).num(q.rgb[2]).endArray();
    w.endObject();
    rec.faceCount = q.faces;
    rec.edgeCount = q.edges;
    rec.solid = q.solid;
    rec.volume = q.p.volume;
    rec.diag = diagOf(q.bb);
  }
  w.endArray();
}

std::string shapeIdFor(ImportCtx& ctx, const TDF_Label& target, const TDF_Label& instLbl) {
  TCollection_AsciiString entryS;
  TDF_Tool::Entry(target, entryS);
  std::string entry = entryS.ToCString();
  auto found = ctx.shapeOfEntry.find(entry);
  if (found != ctx.shapeOfEntry.end()) return found->second;
  auto t0 = Clock::now();
  const std::string sid = "s" + std::to_string(ctx.recs.size());
  ctx.shapeOfEntry.emplace(std::move(entry), sid);
  Pending q;
  q.name = labelName(target);
  if (q.name.empty()) q.name = labelName(instLbl);
  if (q.name.empty()) q.name = sid;
  q.hasColor = labelColor(target, q.rgb);
  if (!q.hasColor) {
    NCollection_Sequence<TDF_Label> subs;
    XCAFDoc_ShapeTool::GetSubShapes(target, subs);
    for (int i = 1; i <= subs.Length() && !q.hasColor; ++i) q.hasColor = labelColor(subs.Value(i), q.rgb);
  }
  if (!q.hasColor && !instLbl.IsNull()) q.hasColor = labelColor(instLbl, q.rgb);
  auto rec = std::make_unique<ShapeRec>();
  rec->id = sid;
  rec->shape = XCAFDoc_ShapeTool::GetShape(target);
  ctx.recs.push_back(std::move(rec));
  ctx.pending.push_back(std::move(q));
  ctx.nameColorMs += msSince(t0);
  return sid;
}

/// A name that only says what kind of B-rep it is ("Solid1", "Body 2", ""), or nothing.
bool typeOnlyName(std::string n) {
  while (!n.empty() && (std::isdigit((unsigned char)n.back()) || std::isspace((unsigned char)n.back()))) n.pop_back();
  std::transform(n.begin(), n.end(), n.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  static const std::set<std::string> kinds = {"", "solid", "body", "shell", "compound", "compsolid", "part"};
  return kinds.count(n) > 0;
}

struct NamedSolid {
  TopoDS_Shape shape;  // located as in the prototype's shape
  TDF_Label label;     // its sub-shape label
  std::string name;
};

/// The solids of a part whose file names each one ("shroud", "bezel": Fusion 360 writes a
/// component's bodies this way; PiFinder's v2 case, 30 Oct 2026). Such a part is several
/// parts. Empty unless the shape is a compound of two or more solids and every solid carries
/// a name that is more than its kind (sub-shape names need read.stepcaf.subshapes.name).
std::vector<NamedSolid> namedSolids(const TDF_Label& target) {
  const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(target);
  if (shape.IsNull() || shape.ShapeType() != TopAbs_COMPOUND) return {};
  NCollection_Sequence<TDF_Label> subs;
  XCAFDoc_ShapeTool::GetSubShapes(target, subs);
  if (subs.Length() < 2) return {};
  std::vector<NamedSolid> out;
  for (TopoDS_Iterator it(shape); it.More(); it.Next()) {
    const TopoDS_Shape& s = it.Value();
    if (s.ShapeType() != TopAbs_SOLID) return {};
    NamedSolid ns{s, TDF_Label(), ""};
    for (int i = 1; i <= subs.Length(); ++i) {
      if (XCAFDoc_ShapeTool::GetShape(subs.Value(i)).TShape() == s.TShape()) {
        ns.label = subs.Value(i);
        ns.name = labelName(ns.label);
        break;
      }
    }
    if (typeOnlyName(ns.name)) return {};
    out.push_back(std::move(ns));
  }
  if (out.size() < 2) return {};
  return out;
}

/// The ShapeId of one named solid of a part (namedSolids), keyed by its sub-shape label.
std::string shapeIdForSolid(ImportCtx& ctx, const NamedSolid& ns, const TDF_Label& target, const TDF_Label& instLbl) {
  TCollection_AsciiString entryS;
  TDF_Tool::Entry(ns.label, entryS);
  std::string entry = entryS.ToCString();
  auto found = ctx.shapeOfEntry.find(entry);
  if (found != ctx.shapeOfEntry.end()) return found->second;
  auto t0 = Clock::now();
  const std::string sid = "s" + std::to_string(ctx.recs.size());
  ctx.shapeOfEntry.emplace(std::move(entry), sid);
  Pending q;
  q.name = ns.name;
  q.hasColor = labelColor(ns.label, q.rgb);
  if (!q.hasColor) q.hasColor = labelColor(target, q.rgb);
  if (!q.hasColor && !instLbl.IsNull()) q.hasColor = labelColor(instLbl, q.rgb);
  auto rec = std::make_unique<ShapeRec>();
  rec->id = sid;
  rec->shape = ns.shape;
  ctx.recs.push_back(std::move(rec));
  ctx.pending.push_back(std::move(q));
  ctx.nameColorMs += msSince(t0);
  return sid;
}

TDF_Label referred(const TDF_Label& l) {
  TDF_Label t;
  if (XCAFDoc_ShapeTool::IsReference(l) && XCAFDoc_ShapeTool::GetReferredShape(l, t)) return t;
  return l;
}

std::string nodeName(const TDF_Label& l, const TDF_Label& target) {
  std::string n = labelName(l);
  if (n.empty()) n = labelName(target);
  return n.empty() ? "unnamed" : n;
}

/// Segment ids for siblings: "<k>:" only where names repeat, k counting from 0 in file order.
std::vector<std::string> segments(const std::vector<std::string>& names) {
  std::map<std::string, int> counts, seen;
  for (const auto& n : names) ++counts[n];
  std::vector<std::string> out;
  for (const auto& n : names) {
    std::string seg = escapeSegment(n);
    if (counts[n] > 1) seg = std::to_string(seen[n]++) + ":" + seg;
    out.push_back(seg);
  }
  return out;
}

void build(ImportCtx& ctx, json::Writer& w, const TDF_Label& lbl, bool isComponent, const std::string& nodeId,
           const std::string& name) {
  const TDF_Label target = referred(lbl);
  gp_Trsf transform = isComponent ? XCAFDoc_ShapeTool::GetLocation(lbl).Transformation()
                                  : XCAFDoc_ShapeTool::GetShape(lbl).Location().Transformation();
  const bool assembly = XCAFDoc_ShapeTool::IsAssembly(target);
  std::string sid;
  const std::vector<NamedSolid> solids = assembly ? std::vector<NamedSolid>() : namedSolids(target);
  if (!solids.empty()) {
    if (!isComponent) transform = gp_Trsf();  // as a free simple shape: the solids carry its location
  } else if (!assembly) {
    // The prototype keeps whatever location its label carries; that is its "own coordinates".
    sid = shapeIdFor(ctx, target, isComponent ? lbl : TDF_Label());
    if (!isComponent) transform = gp_Trsf();  // a free simple shape: its location is in the prototype
  }
  w.beginObject();
  w.key("id").str(nodeId);
  w.key("name").str(name);
  w.key("transform");
  writeMat4(w, transform);
  w.key("children").beginArray();
  if (assembly) {
    NCollection_Sequence<TDF_Label> comps;
    XCAFDoc_ShapeTool::GetComponents(target, comps, false);
    std::vector<TDF_Label> kids;
    std::vector<std::string> names;
    for (int i = 1; i <= comps.Length(); ++i) {
      kids.push_back(comps.Value(i));
      names.push_back(nodeName(kids.back(), referred(kids.back())));
    }
    const auto segs = segments(names);
    for (size_t i = 0; i < kids.size(); ++i)
      build(ctx, w, kids[i], true, nodeId.empty() ? segs[i] : nodeId + "/" + segs[i], names[i]);
  } else if (!solids.empty()) {
    std::vector<std::string> names;
    for (const auto& ns : solids) names.push_back(ns.name);
    const auto segs = segments(names);
    for (size_t i = 0; i < solids.size(); ++i) {
      const std::string childSid = shapeIdForSolid(ctx, solids[i], target, isComponent ? lbl : TDF_Label());
      w.beginObject();
      w.key("id").str(nodeId.empty() ? segs[i] : nodeId + "/" + segs[i]);
      w.key("name").str(names[i]);
      w.key("transform");
      writeMat4(w, gp_Trsf());
      w.key("children").beginArray().endArray();
      w.key("shapeId").str(childSid);
      w.endObject();
    }
  }
  w.endArray();
  if (!assembly && solids.empty()) w.key("shapeId").str(sid);
  w.endObject();
}

std::string listRepr(const std::set<std::string>& s) {
  std::string out = "[";
  for (const auto& x : s) out += (out.size() > 1 ? ", " : "") + repr(x);
  return out + "]";
}

}  // namespace

std::string doImport(const json::Value& req, const uint8_t* bytes, size_t len, json::Writer& timing) {
  const json::Value* deferV = req.get("deferProps");
  const bool deferProps = deferV && deferV->kind == json::Value::Kind::Bool && deferV->b;
  const json::Value* fmtV = req.get("format");
  const std::string fmt = fmtV && fmtV->kind == json::Value::Kind::String ? fmtV->s : "";
  if (fmt != "step" && fmt != "iges" && fmt != "brep")
    throw KernelError("unsupported-format", "format " + (fmtV ? repr(fmt) : std::string("None")) + " is not supported");

  auto t0 = Clock::now();
  std::vector<std::string> warnings;
  std::string sourceUnit = "unknown";
  occ::handle<TDocStd_Document> doc;
  XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", doc);
  XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter);
  MemBuf buf(bytes, len);
  std::istream in(&buf);
  double readMs = 0, transferMs = 0;
  struct CloseDoc {
    occ::handle<TDocStd_Document>& d;
    ~CloseDoc() {
      if (!d.IsNull()) XCAFApp_Application::GetApplication()->Close(d);
    }
  } closer{doc};

  if (fmt == "step") {
    STEPCAFControl_Reader r;
    Interface_Static::SetCVal("xstep.cascade.unit", "MM");
    r.SetColorMode(true);
    r.SetNameMode(true);
    r.SetLayerMode(false);
    r.SetPropsMode(false);
    // Names of solids inside a part, onto their sub-shape labels (namedSolids).
    Interface_Static::SetIVal("read.stepcaf.subshapes.name", 1);
    const IFSelect_ReturnStatus st = r.ReadStream("input.step", in);
    if (st != IFSelect_RetDone) throw KernelError("read-failed", "STEP reader status " + std::to_string(int(st)));
    readMs = msSince(t0);
    {
      NCollection_Sequence<TCollection_AsciiString> a, b, c;
      r.ChangeReader().FileUnits(a, b, c);
      std::set<std::string> units;
      for (int i = 1; i <= a.Length(); ++i) units.insert(unitName(a.Value(i).ToCString()));
      if (units.size() == 1) sourceUnit = *units.begin();
      else if (units.size() > 1)
        warnings.push_back("file declares several length units " + listRepr(units) + "; each item is converted from its own");
    }
    {
      // Looking for wires that cross themselves is up to half of a large import, and changed no
      // line of any of the public files compared (DEPLOY-LOG, 25 Nov 2026).
      DE_ShapeFixParameters fix;
      fix.FixSelfIntersectionMode = DE_ShapeFixParameters::FixMode::NotFix;
      fix.FixIntersectingEdgesMode = DE_ShapeFixParameters::FixMode::NotFix;
      fix.FixIntersectingWiresMode = DE_ShapeFixParameters::FixMode::NotFix;
      r.SetShapeFixParameters(fix);
      r.ChangeReader().SetShapeFixParameters(fix);
    }
    auto t1 = Clock::now();
    if (!r.Transfer(doc)) throw KernelError("read-failed", "STEP transfer failed");
    transferMs = msSince(t1);
  } else if (fmt == "iges") {
    IGESCAFControl_Reader r;
    Interface_Static::SetCVal("xstep.cascade.unit", "MM");
    r.SetColorMode(true);
    r.SetNameMode(true);
    r.SetLayerMode(false);
    // OCCT's IGES library has no stream reader (IGESSelect_WorkLibrary doesn't override
    // ReadStream), so the bytes go through a temporary file: emscripten's in-memory filesystem
    // in the WASM build, /tmp natively. Removed again whatever happens.
    static int igesSeq = 0;
    const std::string tmp = "/tmp/cadoc-import-" + std::to_string(++igesSeq) + ".igs";
    {
      std::ofstream f(tmp, std::ios::binary);
      f.write(reinterpret_cast<const char*>(bytes), std::streamsize(len));
      if (!f) throw KernelError("read-failed", "couldn't stage the IGES file for reading");
    }
    struct RemoveTmp {
      const std::string& p;
      ~RemoveTmp() { std::remove(p.c_str()); }
    } removeTmp{tmp};
    const IFSelect_ReturnStatus st = r.ReadFile(tmp.c_str());
    if (st != IFSelect_RetDone) throw KernelError("read-failed", "IGES reader status " + std::to_string(int(st)));
    readMs = msSince(t0);
    {
      occ::handle<IGESData_IGESModel> model = occ::down_cast<IGESData_IGESModel>(r.Model());
      if (!model.IsNull()) {
        const occ::handle<TCollection_HAsciiString> u = model->GlobalSection().UnitName();
        if (!u.IsNull()) sourceUnit = unitName(u->ToCString());
      }
    }
    auto t1 = Clock::now();
    if (!r.Transfer(doc)) throw KernelError("read-failed", "IGES transfer failed");
    transferMs = msSince(t1);
  } else {  // brep
    TopoDS_Shape shape;
    try {
      BRep_Builder bld;
      BRepTools::Read(shape, in, bld);
    } catch (const Standard_Failure& e) {
      throw KernelError("read-failed", std::string("BRep read failed: ") + e.what());
    }
    if (shape.IsNull()) throw KernelError("read-failed", "BRep file contained no shape");
    XCAFDoc_DocumentTool::ShapeTool(doc->Main())->AddShape(shape, false);
    warnings.push_back("BRep files carry no units; millimetres assumed");
    readMs = msSince(t0);
  }

  auto t2 = Clock::now();
  ImportCtx ctx;
  ctx.st = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  ctx.warnings = std::move(warnings);
  NCollection_Sequence<TDF_Label> roots;
  ctx.st->GetFreeShapes(roots);
  if (roots.Length() == 0) throw KernelError("read-failed", "the file contains no shapes");

  json::Writer tree;
  if (roots.Length() == 1) {
    const TDF_Label lbl = roots.Value(1);
    const std::string nm = nodeName(lbl, lbl);
    build(ctx, tree, lbl, false, escapeSegment(nm), nm);
  } else {
    tree.beginObject().key("id").str("").key("name").str("").key("transform");
    writeMat4(tree, gp_Trsf());
    tree.key("children").beginArray();
    std::vector<TDF_Label> labels;
    std::vector<std::string> names;
    for (int i = 1; i <= roots.Length(); ++i) {
      labels.push_back(roots.Value(i));
      names.push_back(nodeName(labels.back(), labels.back()));
    }
    const auto segs = segments(names);
    for (size_t i = 0; i < labels.size(); ++i) build(ctx, tree, labels[i], false, segs[i], names[i]);
    tree.endArray().endObject();
  }
  const double walkMs = msSince(t2);
  auto t3 = Clock::now();
  const int threads = deferProps ? 1 : propThreads(ctx.recs.size());
  if (deferProps)
    for (size_t i = 0; i < ctx.recs.size(); ++i) {
      Pending& q = ctx.pending[i];
      q.faces = countOf(ctx.recs[i]->shape, TopAbs_FACE);
      q.edges = countOf(ctx.recs[i]->shape, TopAbs_EDGE);
      q.solid = hasSolid(ctx.recs[i]->shape);
    }
  else
    computeAllProps(ctx, threads);
  const double propsWallMs = msSince(t3);
  json::Writer infos;
  finishShapes(ctx, infos, deferProps);
  const double treeMs = msSince(t2);
  double countMs = 0, bboxMs = 0, propsMs = 0;
  for (const auto& q : ctx.pending) countMs += q.countMs, bboxMs += q.bboxMs, propsMs += q.propsMs;

  // The new document replaces the session (and every cache with it).
  Session& s = session();
  s.clear();
  for (auto& r : ctx.recs) {
    s.byId[r->id] = r.get();
    s.shapes.push_back(std::move(r));
  }

  json::Writer w;
  w.beginObject();
  w.key("type").str("import:ok");
  w.key("protocolVersion").integer(1);
  w.key("sourceUnit").str(sourceUnit);
  w.key("root").raw(tree.out);
  w.key("shapes").raw(infos.out);
  w.key("warnings").beginArray();
  for (const auto& x : ctx.warnings) w.str(x);
  w.endArray();
  if (deferProps) w.key("propsDeferred").boolean(true);
  w.endObject();
  s.importJson = w.out;
  timing.key("readMs").num(readMs).key("transferMs").num(transferMs).key("treeAndInfoMs").num(treeMs)
      .key("shapes").integer((long long)s.shapes.size());
  // treeAndInfoMs, split: the tree walk (names and colours inside it), then the per-shape
  // properties (wall, on `propThreads` threads), and their summed thread time by kind.
  timing.key("walkMs").num(walkMs).key("nameColorMs").num(ctx.nameColorMs).key("propsWallMs").num(propsWallMs)
      .key("propThreads").integer(threads).key("countCpuMs").num(countMs).key("bboxCpuMs").num(bboxMs)
      .key("massCpuMs").num(propsMs).key("deferProps").boolean(deferProps);
  return std::move(w.out);
}

std::string doShapeProps(const json::Value& req, json::Writer& timing) {
  const json::Value* list = req.get("shapes");
  if (!list || list->kind != json::Value::Kind::Array) throw KernelError("bad-request", "shapeProps.shapes must be an array");
  Session& s = session();
  auto t0 = Clock::now();
  json::Writer w;
  w.beginObject().key("type").str("shapeProps:ok").key("shapes").beginArray();
  for (const auto& e : list->a) {
    const json::Value* id = e.get("shapeId");
    const json::Value* nm = e.get("name");
    if (!id || id->kind != json::Value::Kind::String) throw KernelError("bad-request", "shapeProps entries need a shapeId");
    auto it = s.byId.find(id->s);
    if (it == s.byId.end()) throw KernelError("bad-request", "unknown shape id " + repr(id->s));
    ShapeRec& rec = *it->second;
    const json::Value* sk = e.get("skipBox");
    Pending q;
    q.name = nm && nm->kind == json::Value::Kind::String ? nm->s : "";
    computeProps(rec, q, sk && sk->kind == json::Value::Kind::Bool && sk->b);
    std::vector<std::string> warns;
    shapeWarnings(rec.id, q, warns);
    w.beginObject();
    w.key("shapeId").str(rec.id);
    writeMeasured(w, q);
    w.key("solid").boolean(q.solid).key("diag").num(diagOf(q.bb));
    w.key("warnings").beginArray();
    for (const auto& x : warns) w.str(x);
    w.endArray();
    if (q.boxSkipped) w.key("boxSkipped").boolean(true);
    w.endObject();
  }
  w.endArray().endObject();
  timing.key("propsMs").num(msSince(t0)).key("shapes").integer((long long)list->a.size());
  return std::move(w.out);
}

std::string doShapeBoxPart(const json::Value& req, json::Writer& timing) {
  const json::Value* list = req.get("shapes");
  if (!list || list->kind != json::Value::Kind::Array) throw KernelError("bad-request", "shapeBoxPart.shapes must be an array");
  Session& s = session();
  auto t0 = Clock::now();
  json::Writer w;
  w.beginObject().key("type").str("shapeBoxPart:ok").key("boxes").beginArray();
  for (const auto& e : list->a) {
    const json::Value* id = e.get("shapeId");
    const json::Value* pt = e.get("part");
    const json::Value* pn = e.get("parts");
    if (!id || id->kind != json::Value::Kind::String) throw KernelError("bad-request", "shapeBoxPart entries need a shapeId");
    if (!pt || pt->kind != json::Value::Kind::Number || !pn || pn->kind != json::Value::Kind::Number)
      throw KernelError("bad-request", "shapeBoxPart entries need part and parts");
    const int parts = (int)pn->n, part = (int)pt->n;
    if (parts != pn->n || part != pt->n || parts < 1 || parts > 64 || part < 0 || part >= parts)
      throw KernelError("bad-request", "shapeBoxPart needs 1 <= parts <= 64 and 0 <= part < parts");
    auto it = s.byId.find(id->s);
    if (it == s.byId.end()) throw KernelError("bad-request", "unknown shape id " + repr(id->s));
    Box3 bb{{0, 0, 0}, {0, 0, 0}};
    const bool ok = boxPart(it->second->shape, part, parts, bb);
    w.beginObject().key("shapeId").str(id->s).key("part").integer(part).key("parts").integer(parts).key("bbox");
    if (ok) {
      w.beginObject();
      w.key("min").beginArray().num(bb.lo[0]).num(bb.lo[1]).num(bb.lo[2]).endArray();
      w.key("max").beginArray().num(bb.hi[0]).num(bb.hi[1]).num(bb.hi[2]).endArray();
      w.endObject();
    } else {
      w.raw("null");
    }
    w.endObject();
  }
  w.endArray().endObject();
  timing.key("boxMs").num(msSince(t0)).key("shapes").integer((long long)list->a.size());
  return std::move(w.out);
}

}  // namespace cadoc
