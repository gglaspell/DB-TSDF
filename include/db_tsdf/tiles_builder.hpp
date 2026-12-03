#ifndef DB_TSDF_TILES_BUILDER_HPP
#define DB_TSDF_TILES_BUILDER_HPP

/*
 * tiles_builder.hpp
 * -----------------
 * Turns a set of LOD triangle meshes into ONE 3D Tiles tileset (GLB content) for ATAK.
 * No VTK / ROS dependency: tiles_export.hpp feeds it plain arrays.
 *
 * Layout (refine = REPLACE, geometric error decreases coarse -> fine):
 *
 *   multi-cell : root (no content, ENU->ECEF transform)
 *                  +- cell tile, coarse GLB
 *                       +- medium GLB
 *                            +- fine GLB
 *                  +- (one such chain per spatial cell)
 *   single cell: root = coarse GLB (ENU->ECEF transform) -> medium -> fine
 *
 * All meshes of one cell share the SAME bounding sphere (built from the vertices of every
 * level assigned to that cell), so a child is always contained in its parent. Triangles are
 * assigned to cells by centroid; there is no clipping, so tiles of neighbouring cells may
 * overlap by up to one triangle edge.
 *
 * Output follows what ATAK's 3D Tiles client was reported to need: asset version "1.0",
 * an ECEF transform on the root, and sphere bounding volumes.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <db_tsdf/geo_utils.hpp>
#include <db_tsdf/glb_writer.hpp>

namespace db_tsdf {
namespace tiles {

// Mesh in a true East-North-Up frame [m] (any origin; the builder re-centres it).
struct TriMesh {
    std::vector<double>   pos;   // 3 per vertex: e, n, u
    std::vector<float>    nrm;   // 3 per vertex: unit normal in the same axes
    std::vector<uint32_t> tri;   // 3 per triangle
    size_t numVerts() const { return pos.size() / 3; }
    size_t numTris() const { return tri.size() / 3; }
};

struct LodLevel {
    double  multiplier{1.0};
    double  geometricError{0.0};
    TriMesh mesh;
};

// Maps a point of the mesh frame (e, n, u) to {lat_deg, lon_deg, ellipsoid height m}.
using LocateFn = std::function<std::array<double, 3>(double, double, double)>;

struct TilesetStats {
    size_t levels{0}, cells{0}, tiles{0}, finestTriangles{0};
    double originLat{0}, originLon{0}, originHeight{0};
    std::string directory;
};

namespace detail {

using Mat4 = std::array<double, 16>;   // column-major

inline Mat4 mul(const Mat4& A, const Mat4& B)
{
    Mat4 C{};
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 4; ++r) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) s += A[k * 4 + r] * B[c * 4 + k];
            C[c * 4 + r] = s;
        }
    return C;
}

inline Mat4 translation(double x, double y, double z)
{
    return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1};
}

struct Box {
    double lo[3] = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    double hi[3] = {-std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()};
    bool valid() const { return lo[0] <= hi[0]; }
    void add(const double* p)
    {
        for (int k = 0; k < 3; ++k) { lo[k] = std::min(lo[k], p[k]); hi[k] = std::max(hi[k], p[k]); }
    }
    void add(const Box& b)
    {
        if (!b.valid()) return;
        add(b.lo);
        add(b.hi);
    }
    double center(int k) const { return 0.5 * (lo[k] + hi[k]); }
    double halfDiagonal() const
    {
        double s = 0.0;
        for (int k = 0; k < 3; ++k) { const double d = 0.5 * (hi[k] - lo[k]); s += d * d; }
        return std::sqrt(s);
    }
};

inline std::string num(double v, int precision = 12)
{
    std::ostringstream o;
    o.imbue(std::locale::classic());
    o.precision(precision);
    o << v;
    return o.str();
}

inline std::string matrixJson(const Mat4& m)
{
    std::string s = "[";
    for (int i = 0; i < 16; ++i) s += (i ? "," : "") + num(m[i], 17);
    return s + "]";
}

inline std::string tileJson(const Mat4* transform, double radius, double error,
                            const std::string& uri, const std::string& children)
{
    std::string s = "{\"boundingVolume\":{\"sphere\":[0,0,0," + num(radius) + "]},";
    s += "\"geometricError\":" + num(error) + ",\"refine\":\"REPLACE\"";
    if (transform) s += ",\"transform\":" + matrixJson(*transform);
    s += ",\"content\":{\"uri\":\"" + uri + "\"}";
    if (!children.empty()) s += ",\"children\":[" + children + "]";
    return s + "}";
}

// Writes the triangles `sel` of `m` as one GLB, vertices relative to `ctr`, in glTF axes (e, u, -n).
inline void writeTileGlb(const std::string& path, const TriMesh& m, const std::vector<uint32_t>& sel,
                         const double ctr[3], std::vector<uint32_t>& remap)
{
    std::vector<float> pos, nrm;
    std::vector<uint32_t> idx;
    std::vector<uint32_t> touched;
    idx.reserve(sel.size() * 3);
    for (uint32_t t : sel) {
        for (int k = 0; k < 3; ++k) {
            const uint32_t v = m.tri[3 * static_cast<size_t>(t) + k];
            if (remap[v] == std::numeric_limits<uint32_t>::max()) {
                remap[v] = static_cast<uint32_t>(pos.size() / 3);
                touched.push_back(v);
                const double e = m.pos[3 * v + 0] - ctr[0];
                const double n = m.pos[3 * v + 1] - ctr[1];
                const double u = m.pos[3 * v + 2] - ctr[2];
                pos.push_back(static_cast<float>(e));
                pos.push_back(static_cast<float>(u));
                pos.push_back(static_cast<float>(-n));
                nrm.push_back(m.nrm[3 * v + 0]);
                nrm.push_back(m.nrm[3 * v + 2]);
                nrm.push_back(-m.nrm[3 * v + 1]);
            }
            idx.push_back(remap[v]);
        }
    }
    for (uint32_t v : touched) remap[v] = std::numeric_limits<uint32_t>::max();
    glb::writeGlb(path, pos, nrm, idx);
}

}  // namespace detail

// Parses "4,2,1" into LOD voxel multipliers sorted COARSE -> FINE (descending, de-duplicated).
// Each value must be a finite number in [1, 64]. On error returns {} and sets `err`.
inline std::vector<double> parseLodMultipliers(const std::string& csv, std::string& err)
{
    err.clear();
    std::vector<double> out;
    std::string tok;
    std::istringstream in(csv);
    in.imbue(std::locale::classic());
    while (std::getline(in, tok, ',')) {
        size_t b = tok.find_first_not_of(" \t"), e = tok.find_last_not_of(" \t");
        if (b == std::string::npos) continue;
        tok = tok.substr(b, e - b + 1);
        char* end = nullptr;
        const double v = std::strtod(tok.c_str(), &end);
        if (end == tok.c_str() || *end != '\0' || !std::isfinite(v) || v < 1.0 || v > 64.0) {
            err = "invalid LOD multiplier '" + tok + "' (each must be a number in [1, 64])";
            return {};
        }
        out.push_back(v);
    }
    if (out.empty() || out.size() > 8) {
        err = "atak_tiles_lod_multipliers needs 1 to 8 comma-separated values, e.g. \"4,2,1\"";
        return {};
    }
    std::sort(out.begin(), out.end(), std::greater<double>());
    out.erase(std::unique(out.begin(), out.end(), [](double a, double b) { return std::fabs(a - b) < 1e-9; }), out.end());
    return out;
}

// levels: ordered COARSE -> FINE. Writes `outDir` (replacing it) containing tileset.json and tiles/*.glb.
inline TilesetStats writeTileset(const std::string& outDir, const std::vector<LodLevel>& levels,
                                 const LocateFn& locate, size_t maxTrisPerTile)
{
    using namespace detail;
    if (levels.empty()) throw std::invalid_argument("writeTileset: no LOD levels.");
    for (const auto& lv : levels) {
        const TriMesh& m = lv.mesh;
        if (m.pos.size() % 3 != 0 || m.nrm.size() != m.pos.size() || m.tri.size() % 3 != 0)
            throw std::invalid_argument("writeTileset: inconsistent mesh arrays.");
        for (uint32_t i : m.tri)
            if (i >= m.numVerts()) throw std::invalid_argument("writeTileset: triangle index out of range.");
    }
    const TriMesh& fine = levels.back().mesh;
    if (fine.numTris() == 0) throw std::runtime_error("The finest LOD mesh has no triangles.");
    maxTrisPerTile = std::max<size_t>(maxTrisPerTile, 1000);

    // Tileset origin = centre of the finest mesh bounding box.
    Box fb;
    for (size_t v = 0; v < fine.numVerts(); ++v) fb.add(&fine.pos[3 * v]);
    const double O[3] = {fb.center(0), fb.center(1), fb.center(2)};
    const std::array<double, 3> geo = locate(O[0], O[1], O[2]);
    if (!std::isfinite(geo[0]) || !std::isfinite(geo[1]) || !std::isfinite(geo[2]) || !geo::utmLatValid(geo[0]))
        throw std::runtime_error("Tileset origin could not be georeferenced.");
    const Mat4 E2E = geo::enuToEcefMatrix(geo[0], geo[1], geo[2]);

    // Spatial cell grid sized from the finest level.
    const size_t want = std::max<size_t>(1, (fine.numTris() + maxTrisPerTile - 1) / maxTrisPerTile);
    const double dx = fb.hi[0] - fb.lo[0], dy = fb.hi[1] - fb.lo[1];
    size_t nx = 1, ny = 1;
    if (want > 1) {
        const double aspect = dx / std::max(dy, 1e-6);
        nx = static_cast<size_t>(std::ceil(std::sqrt(static_cast<double>(want) * aspect)));
        nx = std::min<size_t>(std::max<size_t>(nx, 1), std::min<size_t>(want, 256));
        ny = std::min<size_t>(std::max<size_t>((want + nx - 1) / nx, 1), 256);
    }
    const size_t nCells = nx * ny;
    auto cellOf = [&](double e, double n) -> size_t {
        auto bin = [](double v, double lo, double ext, size_t cnt) -> size_t {
            if (cnt <= 1 || ext <= 0.0) return 0;
            const double f = std::floor((v - lo) / ext * static_cast<double>(cnt));
            return static_cast<size_t>(std::min(std::max(f, 0.0), static_cast<double>(cnt - 1)));
        };
        return bin(n, fb.lo[1], dy, ny) * nx + bin(e, fb.lo[0], dx, nx);
    };

    const size_t L = levels.size();
    std::vector<std::vector<std::vector<uint32_t>>> cellTris(L, std::vector<std::vector<uint32_t>>(nCells));
    std::vector<Box> cellBox(nCells);
    for (size_t l = 0; l < L; ++l) {
        const TriMesh& m = levels[l].mesh;
        for (size_t t = 0; t < m.numTris(); ++t) {
            const double* p0 = &m.pos[3 * static_cast<size_t>(m.tri[3 * t + 0])];
            const double* p1 = &m.pos[3 * static_cast<size_t>(m.tri[3 * t + 1])];
            const double* p2 = &m.pos[3 * static_cast<size_t>(m.tri[3 * t + 2])];
            const size_t c = cellOf((p0[0] + p1[0] + p2[0]) / 3.0, (p0[1] + p1[1] + p2[1]) / 3.0);
            cellTris[l][c].push_back(static_cast<uint32_t>(t));
            cellBox[c].add(p0);
            cellBox[c].add(p1);
            cellBox[c].add(p2);
        }
    }

    const std::string tmpDir = outDir + ".tmp";
    std::error_code ec;
    std::filesystem::remove_all(tmpDir, ec);
    std::filesystem::create_directories(tmpDir + "/tiles");

    TilesetStats st;
    st.levels = L;
    st.finestTriangles = fine.numTris();
    st.originLat = geo[0];
    st.originLon = geo[1];
    st.originHeight = geo[2];
    st.directory = outDir;

    std::vector<std::vector<uint32_t>> remaps(L);
    for (size_t l = 0; l < L; ++l)
        remaps[l].assign(levels[l].mesh.numVerts(), std::numeric_limits<uint32_t>::max());

    std::string heads;           // JSON of the cell chains
    Box allBox;
    const bool single = (nCells == 1);
    double singleRadius = 0.0;

    for (size_t c = 0; c < nCells; ++c) {
        std::vector<size_t> chain;   // non-empty levels, coarse -> fine
        for (size_t l = 0; l < L; ++l)
            if (!cellTris[l][c].empty()) chain.push_back(l);
        if (chain.empty() || !cellBox[c].valid()) continue;

        const double ctr[3] = {cellBox[c].center(0), cellBox[c].center(1), cellBox[c].center(2)};
        const double radius = cellBox[c].halfDiagonal() * (1.0 + 1e-6) + 1e-3;
        allBox.add(cellBox[c]);
        ++st.cells;

        std::string childJson;   // built fine -> coarse
        for (size_t k = chain.size(); k-- > 0;) {
            const size_t l = chain[k];
            const std::string uri = "tiles/c" + std::to_string(c) + "_l" + std::to_string(l) + ".glb";
            writeTileGlb(tmpDir + "/" + uri, levels[l].mesh, cellTris[l][c], ctr, remaps[l]);
            ++st.tiles;

            const bool isHead = (k == 0);
            Mat4 tf{};
            const Mat4* tfp = nullptr;
            if (isHead) {
                tf = translation(ctr[0] - O[0], ctr[1] - O[1], ctr[2] - O[2]);
                if (single) tf = mul(E2E, tf);
                tfp = &tf;
            }
            childJson = tileJson(tfp, radius, levels[l].geometricError, uri, childJson);
        }
        if (single) singleRadius = radius;
        if (!heads.empty()) heads += ",";
        heads += childJson;
    }
    if (st.tiles == 0) throw std::runtime_error("No tiles were produced.");

    double tilesetError = 0.0;
    std::string rootJson;
    if (single) {
        rootJson = heads;
        tilesetError = std::max(2.0 * levels.front().geometricError, 2.0 * singleRadius);
    } else {
        const double R = allBox.halfDiagonal() * (1.0 + 1e-6) + 1e-3;
        const double sc[3] = {allBox.center(0) - O[0], allBox.center(1) - O[1], allBox.center(2) - O[2]};
        tilesetError = std::max(2.0 * levels.front().geometricError, 2.0 * R);
        rootJson = "{\"boundingVolume\":{\"sphere\":[" + num(sc[0]) + "," + num(sc[1]) + "," + num(sc[2]) + "," + num(R) + "]},";
        rootJson += "\"geometricError\":" + num(tilesetError) + ",\"refine\":\"REPLACE\",\"transform\":" + matrixJson(E2E);
        rootJson += ",\"children\":[" + heads + "]}";
    }
    const std::string tileset = "{\"asset\":{\"version\":\"1.0\"},\"geometricError\":" + num(tilesetError) +
                                ",\"root\":" + rootJson + "}\n";
    {
        std::ofstream f(tmpDir + "/tileset.json", std::ios::binary | std::ios::trunc);
        if (!f.is_open()) throw std::runtime_error("Could not write tileset.json");
        f << tileset;
        f.close();
        if (!f) throw std::runtime_error("Failed while writing tileset.json");
    }

    std::filesystem::remove_all(outDir, ec);
    std::filesystem::rename(tmpDir, outDir);
    return st;
}

}  // namespace tiles
}  // namespace db_tsdf

#endif  // DB_TSDF_TILES_BUILDER_HPP
