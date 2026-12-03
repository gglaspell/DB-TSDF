#ifndef DB_TSDF_GEO_UTILS_HPP
#define DB_TSDF_GEO_UTILS_HPP

/*
 * geo_utils.hpp
 * -------------
 * Georeferencing helpers for the DB-TSDF ATAK export (header-only, no
 * external dependencies).
 *
 * Mirrors the Mesh3D pipeline's geo_utils.py, whose formats were verified
 * against a real ATAK export:
 *   - UTM zone / EPSG selection: standard 6-degree zones, EPSG 326zz (N) /
 *     327zz (S), no Norway/Svalbard exceptions (same as utm_epsg_for_lonlat()).
 *   - .prj : WKT1_GDAL for the EPSG-registered WGS84 UTM zone, WITHOUT the
 *     trailing AXIS["Easting",EAST],AXIS["Northing",NORTH] records, i.e. the
 *     output of pyproj's to_wkt(version="WKT1_GDAL", output_axis_rule=False).
 *   - .xyz : a single line "easting northing altitude" (metres, in the CRS
 *     declared by the .prj), six decimals. DB-TSDF always passes altitude = 0
 *     because ATAK renders the ground plane at Z = 0.
 *
 * Forward projection uses Kruger's 6th-order series (Karney 2011), accurate
 * to well below 1 mm inside a UTM zone.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

namespace db_tsdf {
namespace geo {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

struct Utm {
    int    zone{0};
    bool   north{true};
    double easting{0.0};
    double northing{0.0};
    double convergence_rad{0.0};  // grid convergence: true north -> grid north, +clockwise (east of CM)
};

inline double wrapPi(double a)
{
    a = std::fmod(a + kPi, 2.0 * kPi);
    if (a < 0.0) a += 2.0 * kPi;
    return a - kPi;
}

// Standard UTM zone (1..60) containing lon (degrees).
inline int utmZoneFromLon(double lon_deg)
{
    const double lon = std::fmod(std::fmod(lon_deg + 180.0, 360.0) + 360.0, 360.0) - 180.0;
    int zone = static_cast<int>(std::floor((lon + 180.0) / 6.0)) + 1;
    return std::max(1, std::min(60, zone));
}

inline int utmEpsg(int zone, bool north)
{
    return (north ? 32600 : 32700) + zone;
}

inline double utmCentralMeridianDeg(int zone)
{
    return static_cast<double>(zone) * 6.0 - 183.0;
}

// UTM is only defined for -80 <= lat <= 84.
inline bool utmLatValid(double lat_deg)
{
    return std::isfinite(lat_deg) && lat_deg >= -80.0 && lat_deg <= 84.0;
}

// Forward projection of WGS84 lat/lon into a GIVEN zone. Using a fixed zone for
// every sample keeps averaging consistent when the robot is near a zone edge.
inline Utm latLonToUtm(double lat_deg, double lon_deg, int zone, bool north)
{
    constexpr double a  = 6378137.0;
    constexpr double f  = 1.0 / 298.257223563;
    constexpr double k0 = 0.9996;
    const double n  = f / (2.0 - f);
    const double n2 = n * n, n3 = n2 * n, n4 = n3 * n, n5 = n4 * n, n6 = n5 * n;
    const double e  = std::sqrt(f * (2.0 - f));

    const double A = a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0);
    const double alpha[6] = {
        n / 2.0 - 2.0 * n2 / 3.0 + 5.0 * n3 / 16.0 + 41.0 * n4 / 180.0 - 127.0 * n5 / 288.0 + 7891.0 * n6 / 37800.0,
        13.0 * n2 / 48.0 - 3.0 * n3 / 5.0 + 557.0 * n4 / 1440.0 + 281.0 * n5 / 630.0 - 1983433.0 * n6 / 1935360.0,
        61.0 * n3 / 240.0 - 103.0 * n4 / 140.0 + 15061.0 * n5 / 26880.0 + 167603.0 * n6 / 181440.0,
        49561.0 * n4 / 161280.0 - 179.0 * n5 / 168.0 + 6601661.0 * n6 / 7257600.0,
        34729.0 * n5 / 80640.0 - 3418889.0 * n6 / 1995840.0,
        212378941.0 * n6 / 319334400.0};

    const double phi = lat_deg * kDeg2Rad;
    const double lam = (lon_deg - utmCentralMeridianDeg(zone)) * kDeg2Rad;
    const double lamW = wrapPi(lam);

    const double tau   = std::tan(phi);
    const double sigma = std::sinh(e * std::atanh(e * tau / std::sqrt(1.0 + tau * tau)));
    const double tauP  = tau * std::sqrt(1.0 + sigma * sigma) - sigma * std::sqrt(1.0 + tau * tau);
    const double xiP   = std::atan2(tauP, std::cos(lamW));
    const double etaP  = std::asinh(std::sin(lamW) / std::sqrt(tauP * tauP + std::cos(lamW) * std::cos(lamW)));

    double xi = xiP, eta = etaP;
    for (int j = 1; j <= 6; ++j) {
        xi  += alpha[j - 1] * std::sin(2.0 * j * xiP) * std::cosh(2.0 * j * etaP);
        eta += alpha[j - 1] * std::cos(2.0 * j * xiP) * std::sinh(2.0 * j * etaP);
    }

    Utm out;
    out.zone     = zone;
    out.north    = north;
    out.easting  = 500000.0 + k0 * A * eta;
    out.northing = k0 * A * xi + (north ? 0.0 : 10000000.0);
    // Spherical-form convergence; error is far below 1e-4 deg inside a zone.
    out.convergence_rad = std::atan(std::tan(lamW) * std::sin(phi));
    return out;
}

struct LatLon {
    double lat_deg{0.0};
    double lon_deg{0.0};
};

// Inverse of latLonToUtm (Krueger series, Karney 2011): UTM easting/northing -> WGS84 lat/lon.
inline LatLon utmToLatLon(double easting, double northing, int zone, bool north)
{
    constexpr double a  = 6378137.0;
    constexpr double f  = 1.0 / 298.257223563;
    constexpr double k0 = 0.9996;
    const double n  = f / (2.0 - f);
    const double n2 = n * n, n3 = n2 * n, n4 = n3 * n, n5 = n4 * n, n6 = n5 * n;
    const double e  = std::sqrt(f * (2.0 - f));
    const double e2m = 1.0 - e * e;

    const double A = a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0);
    const double beta[6] = {
        n / 2.0 - 2.0 * n2 / 3.0 + 37.0 * n3 / 96.0 - n4 / 360.0 - 81.0 * n5 / 512.0 + 96199.0 * n6 / 604800.0,
        n2 / 48.0 + n3 / 15.0 - 437.0 * n4 / 1440.0 + 46.0 * n5 / 105.0 - 1118711.0 * n6 / 3870720.0,
        17.0 * n3 / 480.0 - 37.0 * n4 / 840.0 - 209.0 * n5 / 4480.0 + 5569.0 * n6 / 90720.0,
        4397.0 * n4 / 161280.0 - 11.0 * n5 / 504.0 - 830251.0 * n6 / 7257600.0,
        4583.0 * n5 / 161280.0 - 108847.0 * n6 / 3991680.0,
        20648693.0 * n6 / 638668800.0};

    const double xi  = (northing - (north ? 0.0 : 10000000.0)) / (k0 * A);
    const double eta = (easting - 500000.0) / (k0 * A);

    double xiP = xi, etaP = eta;
    for (int j = 1; j <= 6; ++j) {
        xiP  -= beta[j - 1] * std::sin(2.0 * j * xi) * std::cosh(2.0 * j * eta);
        etaP -= beta[j - 1] * std::cos(2.0 * j * xi) * std::sinh(2.0 * j * eta);
    }

    const double chi  = std::asin(std::sin(xiP) / std::cosh(etaP));
    const double tauP = std::tan(chi);
    double tau = tauP;
    for (int it = 0; it < 6; ++it) {
        const double sigma = std::sinh(e * std::atanh(e * tau / std::sqrt(1.0 + tau * tau)));
        const double tauPi = tau * std::sqrt(1.0 + sigma * sigma) - sigma * std::sqrt(1.0 + tau * tau);
        tau += (tauP - tauPi) / std::sqrt(1.0 + tauPi * tauPi) *
               (1.0 + e2m * tau * tau) / (e2m * std::sqrt(1.0 + tau * tau));
    }

    LatLon out;
    out.lat_deg = std::atan(tau) * kRad2Deg;
    out.lon_deg = utmCentralMeridianDeg(zone) + std::atan2(std::sinh(etaP), std::cos(xiP)) * kRad2Deg;
    return out;
}

// WGS84 geodetic (deg, deg, ellipsoid height m) -> ECEF [m].
inline std::array<double, 3> geodeticToEcef(double lat_deg, double lon_deg, double h)
{
    constexpr double a  = 6378137.0;
    constexpr double f  = 1.0 / 298.257223563;
    constexpr double e2 = f * (2.0 - f);
    const double phi = lat_deg * kDeg2Rad, lam = lon_deg * kDeg2Rad;
    const double sp = std::sin(phi), cp = std::cos(phi);
    const double N  = a / std::sqrt(1.0 - e2 * sp * sp);
    return {(N + h) * cp * std::cos(lam), (N + h) * cp * std::sin(lam), (N * (1.0 - e2) + h) * sp};
}

// 4x4 COLUMN-MAJOR matrix (3D Tiles `transform` layout) mapping a local East-North-Up frame
// centred at (lat, lon, h) into ECEF: columns = east, north, up, origin.
inline std::array<double, 16> enuToEcefMatrix(double lat_deg, double lon_deg, double h)
{
    const double phi = lat_deg * kDeg2Rad, lam = lon_deg * kDeg2Rad;
    const double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    const std::array<double, 3> o = geodeticToEcef(lat_deg, lon_deg, h);
    return {-sl,      cl,      0.0, 0.0,
            -sp * cl, -sp * sl, cp, 0.0,
            cp * cl,  cp * sl,  sp, 0.0,
            o[0],     o[1],     o[2], 1.0};
}

// WKT1_GDAL for "WGS 84 / UTM zone <zone><N|S>", no trailing AXIS records.
inline std::string utmWktGdal(int zone, bool north)
{
    const std::string hemi = north ? "N" : "S";
    const int cm = static_cast<int>(std::lround(utmCentralMeridianDeg(zone)));
    std::string w;
    w += "PROJCS[\"WGS 84 / UTM zone " + std::to_string(zone) + hemi + "\",";
    w += "GEOGCS[\"WGS 84\",DATUM[\"WGS_1984\",SPHEROID[\"WGS 84\",6378137,298.257223563,"
         "AUTHORITY[\"EPSG\",\"7030\"]],AUTHORITY[\"EPSG\",\"6326\"]],"
         "PRIMEM[\"Greenwich\",0,AUTHORITY[\"EPSG\",\"8901\"]],"
         "UNIT[\"degree\",0.0174532925199433,AUTHORITY[\"EPSG\",\"9122\"]],"
         "AUTHORITY[\"EPSG\",\"4326\"]],";
    w += "PROJECTION[\"Transverse_Mercator\"],";
    w += "PARAMETER[\"latitude_of_origin\",0],";
    w += "PARAMETER[\"central_meridian\"," + std::to_string(cm) + "],";
    w += "PARAMETER[\"scale_factor\",0.9996],";
    w += "PARAMETER[\"false_easting\",500000],";
    w += std::string("PARAMETER[\"false_northing\",") + (north ? "0" : "10000000") + "],";
    w += "UNIT[\"metre\",1,AUTHORITY[\"EPSG\",\"9001\"]],";
    w += "AUTHORITY[\"EPSG\",\"" + std::to_string(utmEpsg(zone, north)) + "\"]]";
    return w;
}

// <stem>.xyz : "easting northing altitude\n"  (DB-TSDF callers pass altitude = 0)
inline void writeXyzFile(const std::string& path, double easting, double northing, double altitude)
{
    char buf[160];
    std::snprintf(buf, sizeof(buf), "%.6f %.6f %.6f\n", easting, northing, altitude);
    std::ofstream f(path);
    if (!f.is_open()) throw std::runtime_error("Could not open " + path + " for writing.");
    f << buf;
}

// <stem>.prj : WKT, no trailing newline (matches geo_utils.py).
inline void writePrjFile(const std::string& path, int zone, bool north)
{
    std::ofstream f(path);
    if (!f.is_open()) throw std::runtime_error("Could not open " + path + " for writing.");
    f << utmWktGdal(zone, north);
}

}  // namespace geo
}  // namespace db_tsdf

#endif  // DB_TSDF_GEO_UTILS_HPP
