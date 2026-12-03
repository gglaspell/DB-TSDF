#ifndef DB_TSDF_TILES_EXPORT_HPP
#define DB_TSDF_TILES_EXPORT_HPP

/*
 * tiles_export.hpp
 * ----------------
 * DB-TSDF surface mesh (vtkPolyData from GRID16::buildSurfaceMesh) -> georeferenced 3D Tiles
 * tileset with GLB content for ATAK.
 *
 *   1. triangulate + weld duplicate vertices (the per-cell marching-cubes meshes are only
 *      appended, so cell borders hold duplicate points; decimating without welding tears holes)
 *   2. decimate cascade fine -> coarse (quadric); reduction between consecutive levels is
 *      1 - (m_prev / m)^2, i.e. voxel multiplier m keeps ~1/m^2 of the triangles
 *   3. per-level point normals, rotate odom axes -> true East-North-Up
 *   4. tiles_builder.hpp writes the tileset (spatial cells x LOD chain)
 *
 * Georeferencing: an odom point p maps to true-ENU offset Rz(theta_true) * p from the odom
 * origin, theta_true = yawGrid - convergence. Its UTM grid position is
 * (originE, originN) + Rz(convergence) * enu, which utmToLatLon turns into lat/lon.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <vtkCellArray.h>
#include <vtkCleanPolyData.h>
#include <vtkDataArray.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataNormals.h>
#include <vtkQuadricDecimation.h>
#include <vtkSmartPointer.h>
#include <vtkTriangleFilter.h>

#include <db_tsdf/geo_utils.hpp>
#include <db_tsdf/tiles_builder.hpp>

namespace db_tsdf {
namespace tiles {

struct AtakTilesGeo {
    double yawGridRad{0.0};        // odom +X vs UTM grid east, CCW [rad]
    double convergenceRad{0.0};    // grid convergence at the site [rad]
    double originE{0.0}, originN{0.0}, originAlt{0.0};   // UTM position of the odom origin
    int    zone{0};
    bool   north{true};
};

struct AtakTilesParams {
    std::vector<double> lodMultipliers{4.0, 2.0, 1.0};   // any order; parseLodMultipliers() sorts
    double baseRes{0.1};           // grid voxel size [m]
    size_t maxTrisPerTile{200000};
    double errorScale{1.0};        // multiplies the geometric error of every LOD
    bool   groundMode{true};       // true: lowest vertex at height 0; false: ellipsoid height = originAlt + z
};

namespace detail {

constexpr double kWeldFraction = 0.1;   // vertex weld tolerance = 10% of a voxel

inline vtkSmartPointer<vtkPolyData> triangulateAndWeld(vtkPolyData* in, double weld)
{
    auto tri1 = vtkSmartPointer<vtkTriangleFilter>::New();
    tri1->SetInputData(in);
    tri1->PassVertsOff();
    tri1->PassLinesOff();
    tri1->Update();

    auto clean = vtkSmartPointer<vtkCleanPolyData>::New();
    clean->SetInputData(tri1->GetOutput());
    clean->SetToleranceIsAbsolute(true);
    clean->SetAbsoluteTolerance(weld);
    clean->ConvertPolysToLinesOn();   // degenerate triangles become lines ...
    clean->Update();

    auto tri2 = vtkSmartPointer<vtkTriangleFilter>::New();   // ... and are dropped here
    tri2->SetInputData(clean->GetOutput());
    tri2->PassVertsOff();
    tri2->PassLinesOff();
    tri2->Update();

    auto out = vtkSmartPointer<vtkPolyData>::New();
    out->ShallowCopy(tri2->GetOutput());
    return out;
}

inline vtkSmartPointer<vtkPolyData> decimate(vtkPolyData* in, double reduction)
{
    auto dec = vtkSmartPointer<vtkQuadricDecimation>::New();
    dec->SetInputData(in);
    dec->SetTargetReduction(reduction);
    dec->Update();
    auto out = vtkSmartPointer<vtkPolyData>::New();
    out->ShallowCopy(dec->GetOutput());
    return out;
}

// Point normals without splitting vertices, so point count and indices are unchanged.
inline vtkSmartPointer<vtkPolyData> withNormals(vtkPolyData* in)
{
    auto nf = vtkSmartPointer<vtkPolyDataNormals>::New();
    nf->SetInputData(in);
    nf->ComputePointNormalsOn();
    nf->ComputeCellNormalsOff();
    nf->SplittingOff();
    nf->ConsistencyOn();
    nf->AutoOrientNormalsOff();
    nf->Update();
    auto out = vtkSmartPointer<vtkPolyData>::New();
    out->ShallowCopy(nf->GetOutput());
    return out;
}

// odom axes -> true East-North-Up (rotation about Z by thetaTrue); u == odom z.
inline TriMesh toTriMesh(vtkPolyData* poly, double thetaTrue)
{
    vtkPoints* pts = poly->GetPoints();
    vtkDataArray* nrm = poly->GetPointData() ? poly->GetPointData()->GetNormals() : nullptr;
    if (!pts || !nrm) throw std::runtime_error("LOD mesh has no points or normals.");

    const double c = std::cos(thetaTrue), s = std::sin(thetaTrue);
    const vtkIdType nP = pts->GetNumberOfPoints();
    TriMesh m;
    m.pos.resize(static_cast<size_t>(nP) * 3);
    m.nrm.resize(static_cast<size_t>(nP) * 3);
    for (vtkIdType i = 0; i < nP; ++i) {
        double p[3], n[3];
        pts->GetPoint(i, p);
        nrm->GetTuple(i, n);
        const size_t k = static_cast<size_t>(i) * 3;
        m.pos[k + 0] = c * p[0] - s * p[1];
        m.pos[k + 1] = s * p[0] + c * p[1];
        m.pos[k + 2] = p[2];
        m.nrm[k + 0] = static_cast<float>(c * n[0] - s * n[1]);
        m.nrm[k + 1] = static_cast<float>(s * n[0] + c * n[1]);
        m.nrm[k + 2] = static_cast<float>(n[2]);
    }

    vtkCellArray* polys = poly->GetPolys();
    if (!polys) throw std::runtime_error("LOD mesh has no polygons.");
    polys->InitTraversal();
    vtkIdType npts = 0;
    const vtkIdType* ids = nullptr;
    while (polys->GetNextCell(npts, ids)) {
        if (npts != 3) continue;
        if (ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2]) continue;
        m.tri.push_back(static_cast<uint32_t>(ids[0]));
        m.tri.push_back(static_cast<uint32_t>(ids[1]));
        m.tri.push_back(static_cast<uint32_t>(ids[2]));
    }
    return m;
}

}  // namespace detail

// `raw` is the mesh in odom coordinates. `outDir` is replaced. Throws on any failure.
inline TilesetStats exportAtakTiles(vtkPolyData* raw, const AtakTilesGeo& g, const AtakTilesParams& p,
                                    const std::string& outDir)
{
    if (!raw || raw->GetNumberOfPoints() == 0 || raw->GetNumberOfPolys() == 0)
        throw std::runtime_error("Surface mesh is empty (no occupied voxels?).");
    if (p.lodMultipliers.empty()) throw std::invalid_argument("bad tile parameters");

    std::vector<double> mults = p.lodMultipliers;   // coarse -> fine
    std::sort(mults.begin(), mults.end(), std::greater<double>());

    const double weld = std::max(p.baseRes * detail::kWeldFraction, 1e-6);
    vtkSmartPointer<vtkPolyData> cur = detail::triangulateAndWeld(raw, weld);
    if (cur->GetNumberOfPolys() == 0) throw std::runtime_error("Surface mesh has no valid triangles after welding.");

    // fine -> coarse decimation cascade
    std::vector<vtkSmartPointer<vtkPolyData>> fineToCoarse;
    double prev = 1.0;
    for (size_t i = mults.size(); i-- > 0;) {
        const double m = mults[i];
        const double ratio = prev / m;
        const double reduction = 1.0 - ratio * ratio;
        if (reduction > 0.01) cur = detail::decimate(cur, reduction);
        if (cur->GetNumberOfPolys() == 0) throw std::runtime_error("Decimation removed every triangle.");
        fineToCoarse.push_back(cur);
        prev = m;
    }

    const double thetaTrue = geo::wrapPi(g.yawGridRad - g.convergenceRad);
    std::vector<LodLevel> levels;   // coarse -> fine
    for (size_t k = fineToCoarse.size(); k-- > 0;) {
        const double m = mults[mults.size() - 1 - k];
        LodLevel lv;
        lv.multiplier = m;
        lv.mesh = detail::toTriMesh(detail::withNormals(fineToCoarse[k]).GetPointer(), thetaTrue);
        const bool finest = (k == 0);
        lv.geometricError = (finest && m <= 1.0 + 1e-9) ? 0.0 : p.errorScale * p.baseRes * m;
        if (lv.mesh.numTris() == 0) throw std::runtime_error("A LOD level has no triangles.");
        levels.push_back(std::move(lv));
    }

    double minU = std::numeric_limits<double>::max();
    const TriMesh& fine = levels.back().mesh;
    for (size_t v = 0; v < fine.numVerts(); ++v) minU = std::min(minU, fine.pos[3 * v + 2]);

    const double cg = std::cos(g.convergenceRad), sg = std::sin(g.convergenceRad);
    const LocateFn locate = [&](double e, double n, double u) -> std::array<double, 3> {
        const double E = g.originE + cg * e - sg * n;
        const double N = g.originN + sg * e + cg * n;
        const geo::LatLon ll = geo::utmToLatLon(E, N, g.zone, g.north);
        const double h = p.groundMode ? (u - minU) : (g.originAlt + u);
        return {ll.lat_deg, ll.lon_deg, h};
    };

    return writeTileset(outDir, levels, locate, p.maxTrisPerTile);
}

}  // namespace tiles
}  // namespace db_tsdf

#endif  // DB_TSDF_TILES_EXPORT_HPP
