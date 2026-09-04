/*
 * TSDFNode: ROS 2 node for LiDAR->TDF mapping.
 * Subscribes to PointCloud2, looks up the transform via tf2_ros::Buffer,
 * filters, transforms, and integrates the cloud into the TSDF grid.
 * Publishes the filtered, global-frame cloud for visualization.
 */

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <array>
#include <atomic>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <filesystem>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <Eigen/Geometry>

// TF2
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

// PCL
#include <pcl/point_types.h>
#include "pcl_conversions/pcl_conversions.h"
#include <pcl/common/transforms.h>

#include <db_tsdf/geo_utils.hpp>
// DB-TSDF
#include <db_tsdf/tsdf3d.hpp>

#ifndef DB_TSDF_MASK_BITS
#define DB_TSDF_MASK_BITS 16
#endif

#if DB_TSDF_MASK_BITS == 16
using TSDFBackend = TSDF3D16;
#elif DB_TSDF_MASK_BITS == 32
using TSDFBackend = TSDF3D32;
#else
#error "DB_TSDF_MASK_BITS must be 16 or 32"
#endif

class TSDFNode : public rclcpp::Node
{
private:
    struct GeoOrigin
    {
        bool configured{false};
        double latitude_deg{0.0};
        double longitude_deg{0.0};
        double ellipsoid_height_m{0.0};
        double map_yaw_rad{0.0};
        std::string altitude_reference{"ellipsoid"};
    };

public:
    TSDFNode(const std::string &node_name)
        : Node(node_name)
    {
        // Parameters
        m_inCloudTopic      = this->declare_parameter<std::string>("in_cloud", "/os_cloud_node/points");
        m_odomFrameId       = this->declare_parameter<std::string>("odom_frame_id", "odom");
        m_fixedFrameId      = this->declare_parameter<std::string>("fixed_frame_id", "");
        m_earthFrameId      = this->declare_parameter<std::string>("earth_frame_id", "earth");
        m_useTf             = this->declare_parameter<bool>("use_tf", true);
        m_useTfTopic        = this->declare_parameter<bool>("use_tf_topic", true);
        m_inTfTopic         = this->declare_parameter<std::string>("in_tf_topic", "/gt_icp/transform");
        m_inGpsTopic        = this->declare_parameter<std::string>("in_gps_topic", "/gps/fix");
        m_outGpsTopic       = this->declare_parameter<std::string>("out_gps_topic", "/current_gps_fix");

        // A map frame is required for a geographically anchored TSDF. Leave
        // fixed_frame_id empty only for legacy local-only deployments, where
        // odom_frame_id remains the transform target.
        if (m_fixedFrameId.empty()) {
            m_fixedFrameId = m_odomFrameId;
            RCLCPP_WARN(this->get_logger(),
                        "fixed_frame_id is unset; using legacy odom_frame_id '%s'. "
                        "Set fixed_frame_id='map' when robot_localization publishes map -> odom.",
                        m_fixedFrameId.c_str());
        }

        m_geoOrigin.configured = this->declare_parameter<bool>("geo_origin_configured", false);
        m_geoOrigin.latitude_deg = this->declare_parameter<double>("geo_origin_latitude", 0.0);
        m_geoOrigin.longitude_deg = this->declare_parameter<double>("geo_origin_longitude", 0.0);
        m_geoOrigin.ellipsoid_height_m = this->declare_parameter<double>("geo_origin_altitude", 0.0);
        m_geoOrigin.map_yaw_rad = this->declare_parameter<double>("geo_origin_yaw", 0.0);
        m_geoOrigin.altitude_reference = this->declare_parameter<std::string>(
            "geo_origin_altitude_reference", "ellipsoid");
        if (m_geoOrigin.configured) {
            validateGeoOrigin(m_geoOrigin);
        }

        m_tdfGridSizeX_low  = this->declare_parameter<double>("tdfGridSizeX_low", -10.0);
        m_tdfGridSizeX_high = this->declare_parameter<double>("tdfGridSizeX_high", 10.0);
        m_tdfGridSizeY_low  = this->declare_parameter<double>("tdfGridSizeY_low", -10.0);
        m_tdfGridSizeY_high = this->declare_parameter<double>("tdfGridSizeY_high", 10.0);
        m_tdfGridSizeZ_low  = this->declare_parameter<double>("tdfGridSizeZ_low", -10.0);
        m_tdfGridSizeZ_high = this->declare_parameter<double>("tdfGridSizeZ_high", 10.0);
        m_tdfGridRes        = this->declare_parameter<double>("tdf_grid_res", 0.10);
        m_tdfMaxCells       = this->declare_parameter<double>("tdf_max_cells", 10000.0);
        m_minRange          = this->declare_parameter<double>("min_range", 1.0);
        m_maxRange          = this->declare_parameter<double>("max_range", 100.0);
        m_PcDownsampling    = this->declare_parameter<int>("pc_downsampling", 1);
        m_occMinHits        = this->declare_parameter<int>("occ_min_hits", 1);
        m_binsAz            = this->declare_parameter<int>("bins_az", 40);
        m_binsEl            = this->declare_parameter<int>("bins_el", 40);
        m_shadowRadius      = this->declare_parameter<int>("shadow_radius", 6);
        m_distanceMode      = this->declare_parameter<std::string>("distance_mode", "L1");
        m_kernelSize        = this->declare_parameter<int>("kernel_size", 11);
        m_verboseInit       = this->declare_parameter<bool>("verbose_init", false);

        m_colorScheme       = this->declare_parameter<std::string>("color_scheme", "grayscale");
        m_colorBins         = this->declare_parameter<int>("color_bins", 32);

        // ATAK georeferencing (NavSatFix + dual-antenna heading -> .prj/.xyz sidecars)
        m_geoMode           = normalizeGeorefMode(this->declare_parameter<std::string>("atak_georef_mode", "auto"));
        m_inNavSatTopic     = this->declare_parameter<std::string>("in_navsat_topic", "/ekf/llh_position");
        m_inHeadingTopic    = this->declare_parameter<std::string>("in_heading_topic", "/ekf/dual_antenna_heading");
        m_gnssBodyFrameId   = this->declare_parameter<std::string>("gnss_body_frame_id", "");
        m_driverNodeName    = this->declare_parameter<std::string>("driver_node_name", "/microstrain_inertial_driver");
        m_geoMaxPosStd      = this->declare_parameter<double>("geo_max_pos_std_m", 3.0);
        m_geoMaxHeadingStd  = this->declare_parameter<double>("geo_max_heading_std_deg", 5.0);
        m_geoMaxAge         = this->declare_parameter<double>("geo_max_age_s", 0.0);
        m_geoSamplePeriod   = this->declare_parameter<double>("geo_min_sample_period_s", 0.5);
        m_geoAvgSamples     = std::max<int>(1, this->declare_parameter<int>("geo_avg_samples", 10));
        m_datumEnabled      = this->declare_parameter<bool>("datum_enabled", false);
        m_datumLat          = this->declare_parameter<double>("datum_lat", 0.0);
        m_datumLon          = this->declare_parameter<double>("datum_lon", 0.0);
        m_datumAlt          = this->declare_parameter<double>("datum_alt", 0.0);
        m_datumYawDeg       = this->declare_parameter<double>("datum_yaw_deg", 0.0);

        {
            std::string conv = this->declare_parameter<std::string>("heading_frame_convention", "ENU");
            std::transform(conv.begin(), conv.end(), conv.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            if (conv != "ENU" && conv != "NED") {
                RCLCPP_WARN(this->get_logger(), "heading_frame_convention '%s' invalid (use ENU or NED). Using ENU.", conv.c_str());
                conv = "ENU";
            }
            m_headingIsNed.store(conv == "NED");
        }

        if (m_kernelSize % 2 == 0) {
            RCLCPP_WARN(this->get_logger(), "Kernel size must be odd! Forcing %d -> %d.", m_kernelSize, m_kernelSize + 1);
            m_kernelSize++;
        }

        if (m_colorBins < 1) {
            RCLCPP_WARN(this->get_logger(), "color_bins must be >= 1. Forcing %d -> 1.", m_colorBins);
            m_colorBins = 1;
            this->set_parameter(rclcpp::Parameter("color_bins", m_colorBins));
        }

        RCLCPP_INFO(this->get_logger(), "------------------------------------------------------");
        RCLCPP_INFO(this->get_logger(), "Initializing DB-TSDF Node with Parameters:");
        RCLCPP_INFO(this->get_logger(), "  Distance Mask:   %d-bit", DB_TSDF_MASK_BITS);
        RCLCPP_INFO(this->get_logger(), " ");

        RCLCPP_INFO(this->get_logger(), "  Grid Params:");
        RCLCPP_INFO(this->get_logger(), "    Resolution:     %.3f m", m_tdfGridRes);
        RCLCPP_INFO(this->get_logger(), "    Max Cells:      %d", (int)m_tdfMaxCells);

        RCLCPP_INFO(this->get_logger(), "  Kernel Params:");
        RCLCPP_INFO(this->get_logger(), "    Kernel Size:    %dx%dx%d", m_kernelSize, m_kernelSize, m_kernelSize);
        RCLCPP_INFO(this->get_logger(), "    Occ. Min. Hits: %d", m_occMinHits);
        RCLCPP_INFO(this->get_logger(), "    Shadow Radius:  %d voxels", m_shadowRadius);
        RCLCPP_INFO(this->get_logger(), "    Distance Mode:  %s", m_distanceMode.c_str());

        RCLCPP_INFO(this->get_logger(), "  Filtering Params:");
        RCLCPP_INFO(this->get_logger(), "    Downsampling:   1 in every %d points", m_PcDownsampling);
        RCLCPP_INFO(this->get_logger(), "    Range (Min/Max):  %.1f m / %.1f m", m_minRange, m_maxRange);

        RCLCPP_INFO(this->get_logger(), "  ATAK Export Params:");
        RCLCPP_INFO(this->get_logger(), "    Color Scheme:   %s", m_colorScheme.c_str());
        RCLCPP_INFO(this->get_logger(), "    Color Bins:     %d", m_colorBins);
        RCLCPP_INFO(this->get_logger(), "    Georef Mode:    %s", m_geoMode.c_str());
        if (m_geoMode != "off") {
            RCLCPP_INFO(this->get_logger(), "    NavSatFix:      %s", m_inNavSatTopic.c_str());
            RCLCPP_INFO(this->get_logger(), "    Heading:        %s (%s, until driver is queried)",
                        m_inHeadingTopic.c_str(), m_headingIsNed.load() ? "NED" : "ENU");
            RCLCPP_INFO(this->get_logger(), "    Manual datum:   %s", m_datumEnabled ? "enabled (fallback)" : "disabled");
        }
        RCLCPP_INFO(this->get_logger(), "    Fixed Frame:    %s", m_fixedFrameId.c_str());
        RCLCPP_INFO(this->get_logger(), "    Geo Origin:     %s", m_geoOrigin.configured ? "configured" : "not configured");

        RCLCPP_INFO(this->get_logger(), "------------------------------------------------------");

        // TF buffer and listener
        m_tfBuffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        m_tfListener = std::make_shared<tf2_ros::TransformListener>(*m_tfBuffer);

        // Publishers
        m_cloudPub = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud", 100);
        m_gpsPub = this->create_publisher<sensor_msgs::msg::NavSatFix>(
            m_outGpsTopic, rclcpp::QoS(1).reliable().transient_local());

        // Subscriptions
        auto qos_keepall_reliable = rclcpp::QoS(rclcpp::KeepAll()).reliable().durability_volatile();

        rclcpp::SubscriptionOptions cloudOptions;
        cloudOptions.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
        m_pcSub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            m_inCloudTopic,
            qos_keepall_reliable,
            std::bind(&TSDFNode::pointcloudCallback, this, std::placeholders::_1), cloudOptions);

        if (m_useTf && m_useTfTopic) {
            RCLCPP_INFO(this->get_logger(), "Using Legacy TF Mode: subscribing to '%s'", m_inTfTopic.c_str());
            m_tfSub = this->create_subscription<geometry_msgs::msg::TransformStamped>(
                m_inTfTopic,
                qos_keepall_reliable,
                std::bind(&TSDFNode::tfCallback, this, std::placeholders::_1));
        } else if (m_useTf) {
            RCLCPP_INFO(this->get_logger(), "Using Generic TF Mode (listening to /tf)");
        }

        // GPS subscription for ATAK-ROS2 geo-referencing
        m_gpsSub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            m_inGpsTopic,
            rclcpp::SensorDataQoS(),
            std::bind(&TSDFNode::gpsCallback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(),
                    "Subscribing to GPS topic '%s'; publishing valid fixes on '%s'",
                    m_inGpsTopic.c_str(), m_outGpsTopic.c_str());

        save_service_pcd_ = this->create_service<std_srvs::srv::Trigger>("/save_grid_pcd",
            std::bind(&TSDFNode::saveGridPCD, this, std::placeholders::_1, std::placeholders::_2));

        save_service_ply_ = this->create_service<std_srvs::srv::Trigger>("/save_grid_ply",
            std::bind(&TSDFNode::saveGridPLY, this, std::placeholders::_1, std::placeholders::_2));

        save_service_csv_ = this->create_service<std_srvs::srv::Trigger>("/save_grid_csv",
            std::bind(&TSDFNode::saveGridCSV, this, std::placeholders::_1, std::placeholders::_2));

        save_service_mesh_ = this->create_service<std_srvs::srv::Trigger>("/save_grid_mesh",
            std::bind(&TSDFNode::saveGridMesh, this, std::placeholders::_1, std::placeholders::_2));

        save_service_atak_ = this->create_service<std_srvs::srv::Trigger>("/save_grid_atak_zip",
            std::bind(&TSDFNode::saveGridAtakZip, this, std::placeholders::_1, std::placeholders::_2));

        m_productsDir = this->declare_parameter<std::string>("atak_products_dir", "");
        if (!m_productsDir.empty()) {
            std::filesystem::create_directories(m_productsDir);
            save_service_catalog_ = this->create_service<std_srvs::srv::Trigger>("/db_tsdf/export_survey_mesh",
                std::bind(&TSDFNode::saveGridAtakZip, this, std::placeholders::_1, std::placeholders::_2));
        }

        // ATAK georeferencing inputs
        if (m_geoMode != "off") {
            m_navSub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
                m_inNavSatTopic, rclcpp::SensorDataQoS(),
                std::bind(&TSDFNode::navSatCallback, this, std::placeholders::_1));

            m_headingSub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                m_inHeadingTopic, rclcpp::SensorDataQoS(),
                std::bind(&TSDFNode::headingCallback, this, std::placeholders::_1));

            // Ask the MicroStrain driver whether it publishes ENU or NED (use_enu_frame).
            // Async client + timer: never blocks the executor and retries until the driver is up.
            m_paramClient = std::make_shared<rclcpp::AsyncParametersClient>(
                this->get_node_base_interface(), this->get_node_topics_interface(),
                this->get_node_graph_interface(), this->get_node_services_interface(),
                m_driverNodeName);
            m_driverQueryTimer = this->create_wall_timer(
                std::chrono::seconds(2), std::bind(&TSDFNode::queryDriverFrameConvention, this));
        }
        get_geo_origin_service_ = this->create_service<std_srvs::srv::Trigger>("/get_geo_origin",
            std::bind(&TSDFNode::getGeoOrigin, this, std::placeholders::_1, std::placeholders::_2));

        // TDF grid allocation
        m_grid3d.setup(m_tdfGridSizeX_low, m_tdfGridSizeX_high,
                       m_tdfGridSizeY_low, m_tdfGridSizeY_high,
                       m_tdfGridSizeZ_low, m_tdfGridSizeZ_high,
                       m_tdfGridRes,
                       m_kernelSize,
                       m_occMinHits,
                       m_binsAz,
                       m_binsEl,
                       m_shadowRadius,
                       m_distanceMode,
                       m_tdfMaxCells,
                       m_verboseInit);

        RCLCPP_INFO(this->get_logger(),
            "DB-TSDF is ready! Grid: %.1f x %.1f x %.1f m @ %.3f m/voxel",
            fabs(m_tdfGridSizeX_high - m_tdfGridSizeX_low),
            fabs(m_tdfGridSizeY_high - m_tdfGridSizeY_low),
            fabs(m_tdfGridSizeZ_high - m_tdfGridSizeZ_low),
            m_tdfGridRes);
    }

    ~TSDFNode() override {
        std::lock_guard<std::mutex> lock(m_exportThreadsMutex);
        for (auto &worker : m_exportThreads) {
            if (worker.joinable()) {
                worker.join();
            }
        }
        RCLCPP_INFO(this->get_logger(), "Node closed successfully.");
    }

private:
    static bool isValidFix(const sensor_msgs::msg::NavSatFix &fix)
    {
        return fix.status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX &&
               std::isfinite(fix.latitude) && std::isfinite(fix.longitude) &&
               std::isfinite(fix.altitude) &&
               fix.latitude >= -90.0 && fix.latitude <= 90.0 &&
               fix.longitude >= -180.0 && fix.longitude <= 180.0;
    }

    static void validateGeoOrigin(const GeoOrigin &origin)
    {
        if (!std::isfinite(origin.latitude_deg) || !std::isfinite(origin.longitude_deg) ||
            !std::isfinite(origin.ellipsoid_height_m) || !std::isfinite(origin.map_yaw_rad) ||
            origin.latitude_deg < -90.0 || origin.latitude_deg > 90.0 ||
            origin.longitude_deg < -180.0 || origin.longitude_deg > 180.0) {
            throw std::invalid_argument(
                "geo_origin_configured requires finite WGS-84 latitude/longitude, "
                "ellipsoid altitude, and map yaw");
        }
        if (origin.altitude_reference != "ellipsoid") {
            throw std::invalid_argument(
                "geo_origin_altitude_reference must be 'ellipsoid'; MSL heights require a geoid conversion");
        }
    }

    static std::string jsonEscape(const std::string &value)
    {
        std::ostringstream escaped;
        for (const unsigned char c : value) {
            switch (c) {
                case '\\': escaped << "\\\\"; break;
                case '"':  escaped << "\\\""; break;
                case '\n': escaped << "\\n"; break;
                case '\r': escaped << "\\r"; break;
                case '\t': escaped << "\\t"; break;
                default:
                    if (c < 0x20) {
                        escaped << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                                << static_cast<int>(c) << std::dec << std::setfill(' ');
                    } else {
                        escaped << c;
                    }
            }
        }
        return escaped.str();
    }

    std::optional<sensor_msgs::msg::NavSatFix> latestGpsSnapshot() const
    {
        std::lock_guard<std::mutex> lock(m_gpsMutex);
        if (!m_hasLatestGps) {
            return std::nullopt;
        }
        return m_latestGps;
    }

    std::string geoReferenceJson(const std::optional<sensor_msgs::msg::NavSatFix> &latest_fix) const
    {
        std::ostringstream json;
        json << std::fixed << std::setprecision(8)
             << "{\n"
             << "  \"schema\": \"db-tsdf-georef/v1\",\n"
             << "  \"coordinate_system\": \"WGS84_ENU\",\n"
             << "  \"earth_frame_id\": \"" << jsonEscape(m_earthFrameId) << "\",\n"
             << "  \"map_frame_id\": \"" << jsonEscape(m_fixedFrameId) << "\",\n"
             << "  \"origin\": {\n"
             << "    \"latitude_deg\": " << m_geoOrigin.latitude_deg << ",\n"
             << "    \"longitude_deg\": " << m_geoOrigin.longitude_deg << ",\n"
             << "    \"ellipsoid_height_m\": " << m_geoOrigin.ellipsoid_height_m << ",\n"
             << "    \"map_x_axis_yaw_from_east_rad\": " << m_geoOrigin.map_yaw_rad << ",\n"
             << "    \"altitude_reference\": \"" << jsonEscape(m_geoOrigin.altitude_reference) << "\"\n"
             << "  },\n"
             << "  \"latest_valid_fix\": ";

        if (!latest_fix) {
            json << "null\n";
        } else {
            const auto &fix = *latest_fix;
            json << "{\n"
                 << "    \"latitude_deg\": " << fix.latitude << ",\n"
                 << "    \"longitude_deg\": " << fix.longitude << ",\n"
                 << "    \"ellipsoid_height_m\": " << fix.altitude << ",\n"
                 << "    \"status\": " << static_cast<int>(fix.status.status) << ",\n"
                 << "    \"position_covariance_type\": "
                 << static_cast<int>(fix.position_covariance_type) << ",\n"
                 << "    \"position_covariance_m2\": ["
                 << fix.position_covariance[0] << ", " << fix.position_covariance[1] << ", "
                 << fix.position_covariance[2] << ", " << fix.position_covariance[3] << ", "
                 << fix.position_covariance[4] << ", " << fix.position_covariance[5] << ", "
                 << fix.position_covariance[6] << ", " << fix.position_covariance[7] << ", "
                 << fix.position_covariance[8] << "],\n"
                 << "    \"timestamp_sec\": " << fix.header.stamp.sec << ",\n"
                 << "    \"timestamp_nanosec\": " << fix.header.stamp.nanosec << "\n"
                 << "  }\n";
        }
        json << "}";
        return json.str();
    }

    void startExport(std::function<void()> job)
    {
        std::lock_guard<std::mutex> lock(m_exportThreadsMutex);
        m_exportThreads.emplace_back([this, job = std::move(job)]() mutable {
            // Services use fixed output names. Serializing exports prevents
            // simultaneous requests from interleaving their OBJ/sidecar/ZIP
            // files while m_gridMutex protects the TSDF itself.
            std::lock_guard<std::mutex> export_lock(m_exportMutex);
            job();
        });
    }

    static std::string normalizeColorScheme(std::string scheme)
    {
        std::transform(scheme.begin(), scheme.end(), scheme.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

        if (scheme == "grayscale" || scheme == "warm" || scheme == "cool" || scheme == "jet") {
            return scheme;
        }
        return "grayscale";
    }

    // Parameters
    std::string m_inCloudTopic;
    std::string m_odomFrameId;
    std::string m_fixedFrameId;
    std::string m_earthFrameId;
    bool m_useTf{true};
    double m_minRange, m_maxRange;
    int m_PcDownsampling;
    int m_kernelSize;
    bool m_verboseInit{false};
    int m_occMinHits;
    int m_binsAz;
    int m_binsEl;
    int m_shadowRadius;
    std::string m_distanceMode;
    std::string m_inTfTopic;
    std::string m_inGpsTopic;
    std::string m_outGpsTopic;
    bool m_useTfTopic{false};

    sensor_msgs::msg::NavSatFix m_latestGps;
    bool m_hasLatestGps{false};
    GeoOrigin m_geoOrigin;
    mutable std::mutex m_gpsMutex;

    std::string m_colorScheme;
    int m_colorBins;

    // TDF grid and geometry
    TSDFBackend m_grid3d;
    double m_tdfGridSizeX_low, m_tdfGridSizeX_high,
           m_tdfGridSizeY_low, m_tdfGridSizeY_high,
           m_tdfGridSizeZ_low, m_tdfGridSizeZ_high,
           m_tdfGridRes, m_tdfMaxCells;
    std::mutex m_gridMutex;

    // TF data
    std::deque<geometry_msgs::msg::TransformStamped> m_tfHist;
    rclcpp::Duration m_maxSkew{0, 100'000'000};
    std::mutex m_tfMutex;
    std::mutex m_exportMutex;
    std::mutex m_exportThreadsMutex;
    std::vector<std::thread> m_exportThreads;

    // ROS interfaces
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_pcSub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_cloudPub;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr m_tfSub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr m_gpsSub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr m_gpsPub;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_pcd_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_ply_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_csv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_mesh_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_atak_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr get_geo_origin_service_;

    // TF management
    std::shared_ptr<tf2_ros::Buffer> m_tfBuffer;
    std::shared_ptr<tf2_ros::TransformListener> m_tfListener;

    // ------------------------------------------------------------------
    // ATAK georeferencing
    // ------------------------------------------------------------------
    // Samples are stored in the (static) odom frame, so they stay valid for as
    // long as odom does not jump; export-time staleness is therefore optional.
    struct FixSample {
        double lat{0}, lon{0}, alt{0};   // WGS84 deg / deg / m (ellipsoid height assumed)
        Eigen::Vector3d p_odom{0, 0, 0}; // GNSS body frame origin in odom [m]
        rclcpp::Time rx;                 // node-clock receive time
    };
    struct HeadingSample {
        double theta_true{0};            // yaw of odom +X from TRUE east, CCW [rad]
        rclcpp::Time rx;
    };
    struct GeoAnchor {
        bool        valid{false};
        std::string source;              // "live" | "datum"
        std::string reason;              // why not valid
        int         zone{0};
        bool        north{true};
        double      originE{0}, originN{0}, originAlt{0};  // UTM position of the odom origin
        double      yawGridRad{0};       // odom +X vs UTM grid east, CCW [rad]
        double      convergenceDeg{0};
        double      spreadM{0};          // max deviation of origin estimates [m]
        int         nFix{0}, nHeading{0};
    };

    std::string m_geoMode{"auto"};       // auto | off | required
    std::string m_inNavSatTopic, m_inHeadingTopic, m_gnssBodyFrameId, m_driverNodeName;
    double m_geoMaxPosStd{3.0}, m_geoMaxHeadingStd{5.0}, m_geoMaxAge{0.0}, m_geoSamplePeriod{0.5};
    int    m_geoAvgSamples{10};
    bool   m_datumEnabled{false};
    double m_datumLat{0}, m_datumLon{0}, m_datumAlt{0}, m_datumYawDeg{0};
    std::atomic<bool> m_headingIsNed{false};

    std::mutex m_geoMutex;
    std::deque<FixSample> m_fixes;
    std::deque<HeadingSample> m_headings;
    rclcpp::Time m_lastFixAccepted{0, 0, RCL_ROS_TIME};
    rclcpp::Time m_lastHeadingAccepted{0, 0, RCL_ROS_TIME};

    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr m_navSub;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_headingSub;
    std::shared_ptr<rclcpp::AsyncParametersClient> m_paramClient;
    rclcpp::TimerBase::SharedPtr m_driverQueryTimer;
    std::atomic<bool> m_driverQueryPending{false};
    int m_driverQueryTries{0};

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_catalog_;
    std::filesystem::path m_productsDir;
    std::atomic<bool> m_atakExportBusy{false};
    std::jthread m_atakExportThread;

    static std::string normalizeGeorefMode(std::string mode)
    {
        std::transform(mode.begin(), mode.end(), mode.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (mode == "auto" || mode == "off" || mode == "required") return mode;
        return "auto";
    }

    void navSatCallback(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
    void headingCallback(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);
    void queryDriverFrameConvention();
    bool lookupBodyInOdom(const std::string& header_frame, const rclcpp::Time& stamp,
                          Eigen::Vector3d& p, double& yaw, std::string& used_frame);
    GeoAnchor resolveGeoAnchor();

    // Callbacks and helpers
    void pointcloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud);
    void tfCallback(geometry_msgs::msg::TransformStamped::ConstSharedPtr msg);
    void gpsCallback(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
    Eigen::Matrix4f getTransformMatrix(const geometry_msgs::msg::TransformStamped& transform_stamped);

    void saveGridPCD(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void saveGridPLY(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void saveGridCSV(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void saveGridMesh(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void saveGridAtakZip(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void saveGridAtakOriginZip(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    void getGeoOrigin(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
};

void TSDFNode::pointcloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud)
{
    auto start = std::chrono::steady_clock::now();
    static size_t counter = 0;
    counter++;

    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();

    rclcpp::Time t_query = cloud->header.stamp;
    if (t_query.nanoseconds() == 0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Cloud timestamp is 0. Using latest available transform (rclcpp::Time(0)).");
        t_query = rclcpp::Time(0);
    }

    if (m_useTf) {
        if (m_useTfTopic) {
            std::lock_guard<std::mutex> lock(m_tfMutex);
            if (m_tfHist.empty()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "No TF received yet on LEGACY topic %s -> discarding cloud",
                                     m_inTfTopic.c_str());
                return;
            }

            auto best_it = m_tfHist.begin();
            auto best_dt = rclcpp::Duration::from_nanoseconds(
                std::llabs((t_query - best_it->header.stamp).nanoseconds()));

            for (auto it = std::next(m_tfHist.begin()); it != m_tfHist.end(); ++it) {
                auto dt = rclcpp::Duration::from_nanoseconds(
                    std::llabs((t_query - it->header.stamp).nanoseconds()));
                if (dt < best_dt) {
                    best_dt = dt;
                    best_it = it;
                }
            }

            if (best_dt > m_maxSkew) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Best legacy TF deltaT (%.3f ms) > max_skew -> discarding cloud",
                                     best_dt.seconds() * 1e3);
                return;
            }
            T = getTransformMatrix(*best_it);

        } else {
            try {
                geometry_msgs::msg::TransformStamped tf_msg;
                tf_msg = m_tfBuffer->lookupTransform(
                    m_fixedFrameId,
                    cloud->header.frame_id,
                    t_query,
                    rclcpp::Duration(0, 100000000)
                );
                T = getTransformMatrix(tf_msg);
            } catch (const tf2::TransformException &ex) {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "Could not transform %s to fixed frame %s: %s",
                    cloud->header.frame_id.c_str(), m_fixedFrameId.c_str(), ex.what()
                );
                return;
            }
        }
    }

    pcl::PointCloud<pcl::PointXYZ> pcl_in;
    pcl::fromROSMsg(*cloud, pcl_in);

    pcl::PointCloud<pcl::PointXYZ> pcl_filtered;
    pcl_filtered.reserve(pcl_in.size());

    const double min_sq = m_minRange * m_minRange;
    const double max_sq = m_maxRange * m_maxRange;
    int cnt = 0;

    for (const auto &p : pcl_in) {
        const double d2 = p.x*p.x + p.y*p.y + p.z*p.z;
        if (d2 < min_sq || d2 > max_sq) continue;
        if (cnt++ % m_PcDownsampling) continue;
        pcl_filtered.points.push_back(p);
    }

    pcl_filtered.width = pcl_filtered.points.size();
    pcl_filtered.height = 1;
    pcl_filtered.is_dense = true;

    pcl::PointCloud<pcl::PointXYZ> pcl_out;
    pcl::transformPointCloud(pcl_filtered, pcl_out, T);

    std::vector<pcl::PointXYZ> pts_global(pcl_out.points.begin(), pcl_out.points.end());
    Eigen::Vector3f sensor_position = T.block<3,1>(0,3);
    {
        std::lock_guard<std::mutex> lock(m_gridMutex);
        m_grid3d.loadCloud(pts_global, sensor_position);
    }

    sensor_msgs::msg::PointCloud2 cloud_corrected;
    pcl::toROSMsg(pcl_out, cloud_corrected);
    cloud_corrected.header = cloud->header;
    cloud_corrected.header.frame_id = m_fixedFrameId;
    m_cloudPub->publish(cloud_corrected);

    auto end = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double,std::milli>(end - start).count();
    RCLCPP_INFO(this->get_logger(), "Received frame #%zu · time = %.3f ms", counter, ms);
}

void TSDFNode::tfCallback(geometry_msgs::msg::TransformStamped::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(m_tfMutex);
    m_tfHist.push_back(*msg);
    while (m_tfHist.size() > 100)
        m_tfHist.pop_front();
}

void TSDFNode::gpsCallback(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
{
    if (!isValidFix(*msg)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Ignoring invalid NavSatFix on '%s' (status=%d, lat=%.8f, lon=%.8f, alt=%.3f)",
            m_inGpsTopic.c_str(), msg->status.status, msg->latitude, msg->longitude, msg->altitude);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(m_gpsMutex);
        m_latestGps = *msg;
        m_hasLatestGps = true;
    }
    // The outgoing topic is a retained, valid-fix-only handoff for the
    // ATAK/TAK bridge. It is deliberately not used as the map datum.
    m_gpsPub->publish(*msg);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Valid GPS fix: lat=%.6f lon=%.6f ellipsoid_alt=%.2f (status=%d)",
        msg->latitude, msg->longitude, msg->altitude, msg->status.status);
}

Eigen::Matrix4f TSDFNode::getTransformMatrix(const geometry_msgs::msg::TransformStamped& transform_stamped)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();

    Eigen::Quaternionf q(
        transform_stamped.transform.rotation.w,
        transform_stamped.transform.rotation.x,
        transform_stamped.transform.rotation.y,
        transform_stamped.transform.rotation.z
    );
    Eigen::Matrix3f rotation = q.toRotationMatrix();

    Eigen::Vector3f translation(
        transform_stamped.transform.translation.x,
        transform_stamped.transform.translation.y,
        transform_stamped.transform.translation.z
    );

    transform.block<3,3>(0,0) = rotation;
    transform.block<3,1>(0,3) = translation;

    return transform;
}

// ros2 service call /save_grid_pcd std_srvs/srv/Trigger
void TSDFNode::saveGridPCD(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "Exporting grid to PCD (grid_data.pcd)...");
    startExport([this]() {
        try {
            std::lock_guard<std::mutex> lock(m_gridMutex);
            m_grid3d.exportGridToPCD("grid_data.pcd", 1);
            RCLCPP_INFO(this->get_logger(), "PCD export finished: grid_data.pcd");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "PCD export failed: %s", e.what());
        }
    });

    response->success = true;
    response->message = "PCD export started in the background.";
}

// ros2 service call /save_grid_ply std_srvs/srv/Trigger
void TSDFNode::saveGridPLY(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "Exporting grid to PLY (grid_data.ply)...");
    startExport([this]() {
        try {
            std::lock_guard<std::mutex> lock(m_gridMutex);
            m_grid3d.exportGridToPLY("grid_data.ply", 1);
            RCLCPP_INFO(this->get_logger(), "PLY export finished: grid_data.ply");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "PLY export failed: %s", e.what());
        }
    });

    response->success = true;
    response->message = "PLY export started in the background.";
}

// ros2 service call /save_grid_csv std_srvs/srv/Trigger
void TSDFNode::saveGridCSV(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "Exporting subgrid cells to CSV (grid_data_csv/)...");
    startExport([this]() {
        try {
            std::lock_guard<std::mutex> lock(m_gridMutex);
            m_grid3d.exportSubgridToCSV("grid_data_csv", 1);
            RCLCPP_INFO(this->get_logger(), "CSV export finished: grid_data_csv/");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "CSV export failed: %s", e.what());
        }
    });

    response->success = true;
    response->message = "CSV export started in the background.";
}

// ros2 service call /save_grid_mesh std_srvs/srv/Trigger
void TSDFNode::saveGridMesh(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    constexpr float iso = 0.0f;
    RCLCPP_INFO(this->get_logger(), "Exporting grid to mesh (mesh.stl, iso=%.3f)...", iso);
    startExport([this, iso]() {
        try {
            std::lock_guard<std::mutex> lock(m_gridMutex);
            m_grid3d.exportMesh("mesh.stl", iso);
            RCLCPP_INFO(this->get_logger(), "Mesh export finished: mesh.stl");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Mesh export failed: %s", e.what());
        }
    });

    response->success = true;
    response->message = "Mesh export started in the background.";
}

// ---------------------------------------------------------------------------
// ATAK georeferencing: input callbacks
// ---------------------------------------------------------------------------

// Resolves the pose of the GNSS/IMU body frame in odom at `stamp`.
// Returns the body-frame origin (p) and the yaw of its +X axis projected on the odom XY plane.
// In NED mode the MicroStrain driver appends "_ned" to its frame ids; the heading is converted
// to a ROS-convention (ENU) yaw, so the un-suffixed frame is tried first.
bool TSDFNode::lookupBodyInOdom(const std::string& header_frame, const rclcpp::Time& stamp,
                                Eigen::Vector3d& p, double& yaw, std::string& used_frame)
{
    std::string frame = !m_gnssBodyFrameId.empty() ? m_gnssBodyFrameId : header_frame;
    if (frame.empty()) frame = "imu_link";   // microstrain_inertial_driver default frame_id
    if (frame.front() == '/') frame.erase(0, 1);

    std::vector<std::string> candidates;
    const std::string suffix = "_ned";
    if (m_headingIsNed.load() && frame.size() > suffix.size() &&
        frame.compare(frame.size() - suffix.size(), suffix.size(), suffix) == 0) {
        candidates.push_back(frame.substr(0, frame.size() - suffix.size()));
    }
    candidates.push_back(frame);

    rclcpp::Time t = stamp;
    if (t.nanoseconds() == 0) t = rclcpp::Time(0);

    std::string lastError;
    for (const auto& cand : candidates) {
        try {
            const auto tf = m_tfBuffer->lookupTransform(
                m_fixedFrameId, cand, t, rclcpp::Duration(0, 50000000));
            const Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                                       tf.transform.rotation.y, tf.transform.rotation.z);
            if (q.norm() < 1e-6) { lastError = "zero quaternion"; continue; }
            const Eigen::Matrix3d R = q.normalized().toRotationMatrix();
            p = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y,
                                tf.transform.translation.z);
            yaw = std::atan2(R(1, 0), R(0, 0));
            used_frame = cand;
            return true;
        } catch (const tf2::TransformException& ex) {
            lastError = ex.what();
        }
    }

    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Georef: no TF %s -> %s (%s). Sample dropped.",
                         m_fixedFrameId.c_str(), frame.c_str(), lastError.c_str());
    return false;
}

void TSDFNode::navSatCallback(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
{
    using sensor_msgs::msg::NavSatFix;
    using sensor_msgs::msg::NavSatStatus;

    const rclcpp::Time now = this->get_clock()->now();
    {
        std::lock_guard<std::mutex> lk(m_geoMutex);
        const double dt = (now - m_lastFixAccepted).seconds();
        if (m_lastFixAccepted.nanoseconds() != 0 && dt >= 0.0 && dt < m_geoSamplePeriod) return;
    }

    if (msg->status.status < NavSatStatus::STATUS_FIX) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Georef: NavSatFix status = NO_FIX on %s. Sample dropped.", m_inNavSatTopic.c_str());
        return;
    }
    if (!std::isfinite(msg->latitude) || !std::isfinite(msg->longitude) ||
        !std::isfinite(msg->altitude) || !db_tsdf::geo::utmLatValid(msg->latitude)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Georef: NavSatFix has non-finite values or latitude outside UTM range. Sample dropped.");
        return;
    }
    if (msg->position_covariance_type != NavSatFix::COVARIANCE_TYPE_UNKNOWN && m_geoMaxPosStd > 0.0) {
        const double var = std::max(msg->position_covariance[0], msg->position_covariance[4]);
        if (std::isfinite(var) && var > 0.0 && std::sqrt(var) > m_geoMaxPosStd) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "Georef: horizontal sigma %.2f m > geo_max_pos_std_m (%.2f). Sample dropped.",
                                 std::sqrt(var), m_geoMaxPosStd);
            return;
        }
    }

    Eigen::Vector3d p;
    double yawBody = 0.0;
    std::string used;
    if (!lookupBodyInOdom(msg->header.frame_id, msg->header.stamp, p, yawBody, used)) return;

    // TODO(lever-arm): the GQ7 reference point is assumed to coincide with the origin of its TF
    // frame. If the GNSS position reference is offset from that frame, correct it HERE, e.g.
    //     p += R_odom_body * gnss_lever_arm_xyz;     // body-frame offset [m]
    // (R_odom_body is available from the lookupTransform in lookupBodyInOdom()). Sensor-to-LiDAR
    // offsets do NOT need handling here: the cloud is already expressed in odom.

    FixSample s;
    s.lat = msg->latitude;
    s.lon = msg->longitude;
    s.alt = msg->altitude;   // assumed WGS84 ellipsoid height (verify against the GQ7 LLH field)
    s.p_odom = p;
    s.rx = now;

    std::lock_guard<std::mutex> lk(m_geoMutex);
    m_fixes.push_back(s);
    while (static_cast<int>(m_fixes.size()) > m_geoAvgSamples) m_fixes.pop_front();
    m_lastFixAccepted = now;
}

void TSDFNode::headingCallback(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
{
    const rclcpp::Time now = this->get_clock()->now();
    {
        std::lock_guard<std::mutex> lk(m_geoMutex);
        const double dt = (now - m_lastHeadingAccepted).seconds();
        if (m_lastHeadingAccepted.nanoseconds() != 0 && dt >= 0.0 && dt < m_geoSamplePeriod) return;
    }

    const auto& o = msg->pose.pose.orientation;
    if (!std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) || !std::isfinite(o.w)) return;
    const Eigen::Quaterniond qh(o.w, o.x, o.y, o.z);
    if (qh.norm() < 1e-6) return;

    // Only yaw is populated. Yaw variance is covariance[5][5] (index 35); 0 means "unknown".
    const double yawVar = msg->pose.covariance[35];
    if (m_geoMaxHeadingStd > 0.0 && std::isfinite(yawVar) && yawVar > 0.0) {
        const double sigmaDeg = std::sqrt(yawVar) * db_tsdf::geo::kRad2Deg;
        if (sigmaDeg > m_geoMaxHeadingStd) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "Georef: heading sigma %.2f deg > geo_max_heading_std_deg (%.2f). Sample dropped.",
                                 sigmaDeg, m_geoMaxHeadingStd);
            return;
        }
    }

    // Body yaw in the driver's world convention.
    //   ENU: CCW from east.   NED: clockwise from north -> psi_enu = pi/2 - psi_ned.
    const Eigen::Matrix3d Rh = qh.normalized().toRotationMatrix();
    const double psi = std::atan2(Rh(1, 0), Rh(0, 0));
    const double psiEnu = m_headingIsNed.load() ? (db_tsdf::geo::kPi / 2.0 - psi) : psi;

    Eigen::Vector3d p;
    double yawBodyInOdom = 0.0;
    std::string used;
    if (!lookupBodyInOdom(msg->header.frame_id, msg->header.stamp, p, yawBodyInOdom, used)) return;

    HeadingSample h;
    h.theta_true = db_tsdf::geo::wrapPi(psiEnu - yawBodyInOdom);   // odom +X from TRUE east, CCW
    h.rx = now;

    std::lock_guard<std::mutex> lk(m_geoMutex);
    m_headings.push_back(h);
    while (static_cast<int>(m_headings.size()) > m_geoAvgSamples) m_headings.pop_front();
    m_lastHeadingAccepted = now;
}

// Reads `use_enu_frame` from the MicroStrain driver (default node: /microstrain_inertial_driver).
// Falls back to the heading_frame_convention parameter (default ENU) if it cannot be read.
void TSDFNode::queryDriverFrameConvention()
{
    constexpr int kMaxTries = 30;   // 30 x 2 s = 60 s
    if (m_driverQueryPending.load()) return;

    if (++m_driverQueryTries > kMaxTries) {
        RCLCPP_WARN(this->get_logger(),
                    "Georef: could not read 'use_enu_frame' from '%s'. Assuming heading_frame_convention = %s.",
                    m_driverNodeName.c_str(), m_headingIsNed.load() ? "NED" : "ENU");
        m_driverQueryTimer->cancel();
        return;
    }
    if (!m_paramClient->service_is_ready()) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                             "Georef: waiting for parameter service of '%s'...", m_driverNodeName.c_str());
        return;
    }

    m_driverQueryPending.store(true);
    m_paramClient->get_parameters(
        {"use_enu_frame"},
        [this](std::shared_future<std::vector<rclcpp::Parameter>> fut) {
            m_driverQueryPending.store(false);
            try {
                const auto params = fut.get();
                if (!params.empty() && params[0].get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
                    const bool enu = params[0].as_bool();
                    m_headingIsNed.store(!enu);
                    this->set_parameter(rclcpp::Parameter("heading_frame_convention", enu ? "ENU" : "NED"));
                    RCLCPP_INFO(this->get_logger(), "Georef: driver '%s' use_enu_frame = %s -> heading convention %s.",
                                m_driverNodeName.c_str(), enu ? "true" : "false", enu ? "ENU" : "NED");
                } else {
                    RCLCPP_WARN(this->get_logger(),
                                "Georef: 'use_enu_frame' is not set on '%s'. Assuming heading_frame_convention = %s.",
                                m_driverNodeName.c_str(), m_headingIsNed.load() ? "NED" : "ENU");
                }
                m_driverQueryTimer->cancel();
            } catch (const std::exception& e) {
                RCLCPP_WARN(this->get_logger(), "Georef: parameter query failed (%s). Will retry.", e.what());
            }
        });
}

// Combines the latest GNSS fixes + heading (or the manual datum) into the UTM position and the
// grid yaw of the odom origin. Called from the service callback; cheap.
TSDFNode::GeoAnchor TSDFNode::resolveGeoAnchor()
{
    GeoAnchor a;
    std::vector<FixSample> fixes;
    std::vector<HeadingSample> heads;
    {
        std::lock_guard<std::mutex> lk(m_geoMutex);
        fixes.assign(m_fixes.begin(), m_fixes.end());
        heads.assign(m_headings.begin(), m_headings.end());
    }

    const rclcpp::Time now = this->get_clock()->now();
    std::string liveReason;
    if (fixes.empty()) {
        liveReason = "no valid NavSatFix received on " + m_inNavSatTopic;
    } else if (heads.empty()) {
        liveReason = "no valid heading received on " + m_inHeadingTopic;
    } else if (m_geoMaxAge > 0.0 &&
               ((now - fixes.back().rx).seconds() > m_geoMaxAge ||
                (now - heads.back().rx).seconds() > m_geoMaxAge)) {
        liveReason = "GNSS/heading data older than geo_max_age_s";
    }

    namespace geo = db_tsdf::geo;

    if (liveReason.empty()) {
        const FixSample& last = fixes.back();
        const int zone = geo::utmZoneFromLon(last.lon);
        const bool north = last.lat >= 0.0;
        const geo::Utm ref = geo::latLonToUtm(last.lat, last.lon, zone, north);

        double sx = 0.0, sy = 0.0;   // circular mean of the heading samples
        for (const auto& h : heads) { sx += std::sin(h.theta_true); sy += std::cos(h.theta_true); }
        const double thetaTrue = std::atan2(sx, sy);

        // True-east yaw -> UTM-grid yaw: the mesh axes are grid east/north, which differ from
        // true east/north by the meridian convergence at the site.
        const double yawGrid = geo::wrapPi(thetaTrue + ref.convergence_rad);
        const double c = std::cos(yawGrid), s = std::sin(yawGrid);

        std::vector<Eigen::Vector3d> origins;
        origins.reserve(fixes.size());
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto& f : fixes) {
            const geo::Utm u = geo::latLonToUtm(f.lat, f.lon, zone, north);
            // GNSS position = origin + Rz(yawGrid) * p_odom  ->  origin = GNSS - Rz * p_odom
            const Eigen::Vector3d o(u.easting  - (c * f.p_odom.x() - s * f.p_odom.y()),
                                    u.northing - (s * f.p_odom.x() + c * f.p_odom.y()),
                                    f.alt      - f.p_odom.z());
            origins.push_back(o);
            mean += o;
        }
        mean /= static_cast<double>(origins.size());
        double spread = 0.0;
        for (const auto& o : origins) spread = std::max(spread, (o - mean).norm());

        a.valid = true;
        a.source = "live";
        a.zone = zone;
        a.north = north;
        a.originE = mean.x();
        a.originN = mean.y();
        a.originAlt = mean.z();
        a.yawGridRad = yawGrid;
        a.convergenceDeg = ref.convergence_rad * geo::kRad2Deg;
        a.spreadM = spread;
        a.nFix = static_cast<int>(fixes.size());
        a.nHeading = static_cast<int>(heads.size());
        return a;
    }

    if (m_datumEnabled) {
        if (!geo::utmLatValid(m_datumLat)) {
            a.reason = liveReason + "; manual datum latitude is outside the UTM range";
            return a;
        }
        const int zone = geo::utmZoneFromLon(m_datumLon);
        const bool north = m_datumLat >= 0.0;
        const geo::Utm u = geo::latLonToUtm(m_datumLat, m_datumLon, zone, north);
        a.valid = true;
        a.source = "datum";
        a.zone = zone;
        a.north = north;
        a.originE = u.easting;
        a.originN = u.northing;
        a.originAlt = m_datumAlt;
        a.yawGridRad = geo::wrapPi(m_datumYawDeg * geo::kDeg2Rad + u.convergence_rad);
        a.convergenceDeg = u.convergence_rad * geo::kRad2Deg;
        return a;
    }

    a.reason = liveReason + "; manual datum disabled";
    return a;
}

// ros2 service call /save_grid_atak_zip std_srvs/srv/Trigger
//
// Writes atak_mesh.obj/.mtl and, when a georeference is available, atak_mesh.xyz/.prj, then zips
// them into atak_mesh.zip. atak_georef_mode:
//   auto     - georeference if NavSatFix + heading (or the manual datum) are available, else OBJ/MTL only
//   off      - always OBJ/MTL only
//   required - fail (no files written) if no georeference is available
void TSDFNode::saveGridAtakZip(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if (m_geoOrigin.configured && m_productsDir.empty()) {
        saveGridAtakOriginZip({}, response);
        return;
    }
    constexpr float iso = 0.0f;

    std::string colorScheme = normalizeColorScheme(this->get_parameter("color_scheme").as_string());
    int colorBins = this->get_parameter("color_bins").as_int();
    if (colorBins < 1) colorBins = 1;

    bool expected = false;
    if (!m_atakExportBusy.compare_exchange_strong(expected, true)) {
        response->success = false;
        response->message = "An ATAK export is already running.";
        return;
    }

    GeoAnchor anchor;
    if (m_geoMode != "off") {
        anchor = resolveGeoAnchor();
    } else {
        anchor.reason = "atak_georef_mode is 'off'";
    }

    if (m_geoMode == "required" && !anchor.valid) {
        m_atakExportBusy.store(false);
        response->success = false;
        response->message = "ATAK export aborted (atak_georef_mode=required): " + anchor.reason;
        RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        return;
    }

    std::ostringstream msg;
    if (anchor.valid) {
        msg << std::fixed << std::setprecision(1);
        msg << "ATAK export started: georeferenced (" << anchor.source << ", EPSG:"
            << db_tsdf::geo::utmEpsg(anchor.zone, anchor.north)
            << ", UTM " << anchor.zone << (anchor.north ? "N" : "S")
            << ", grid yaw " << anchor.yawGridRad * db_tsdf::geo::kRad2Deg << " deg)";
        RCLCPP_INFO(this->get_logger(),
                    "ATAK georef [%s]: UTM %d%s origin E=%.3f N=%.3f alt=%.3f, grid yaw=%.2f deg "
                    "(convergence %.3f deg), %d fix / %d heading samples, origin spread %.3f m",
                    anchor.source.c_str(), anchor.zone, anchor.north ? "N" : "S",
                    anchor.originE, anchor.originN, anchor.originAlt,
                    anchor.yawGridRad * db_tsdf::geo::kRad2Deg, anchor.convergenceDeg,
                    anchor.nFix, anchor.nHeading, anchor.spreadM);
        if (anchor.spreadM > 2.0) {
            RCLCPP_WARN(this->get_logger(),
                        "ATAK georef: origin estimates spread %.2f m across fixes - check odom drift, heading or lever arm.",
                        anchor.spreadM);
        }
    } else {
        msg << "ATAK export started: NOT georeferenced, OBJ/MTL only (" << anchor.reason << ")";
        RCLCPP_WARN(this->get_logger(), "ATAK export without georeference: %s", anchor.reason.c_str());
    }

    RCLCPP_INFO(this->get_logger(),
                "Exporting ATAK package (atak_mesh.obj/.mtl%s/.zip, scheme=%s, bins=%d, iso=%.3f)...",
                anchor.valid ? "/.xyz/.prj" : "", colorScheme.c_str(), colorBins, iso);

    std::string productName;
    if (!m_productsDir.empty()) {
        productName = "db-tsdf-" + boost::uuids::to_string(boost::uuids::random_generator()()) + ".zip";
        msg << ". Survey product: " << productName;
    }

    m_atakExportThread = std::jthread([this, colorScheme, colorBins, iso, anchor, productName]() {
        struct BusyGuard {
            std::atomic<bool>& flag;
            ~BusyGuard() { flag.store(false); }
        } guard{m_atakExportBusy};

        const std::string base = "atak_mesh";
        const std::string objFile = base + ".obj";
        const std::string mtlFile = base + ".mtl";
        const std::string xyzFile = base + ".xyz";
        const std::string prjFile = base + ".prj";
        const std::string zipFile = base + ".zip";
        const std::string originFile = base + ".origin.json";

        try {
            // Remove stale outputs: `zip` would otherwise UPDATE an existing archive and keep
            // old .xyz/.prj entries from a previous (georeferenced) export.
            std::error_code ec;
            std::filesystem::remove(zipFile, ec);
            std::filesystem::remove(xyzFile, ec);
            std::filesystem::remove(prjFile, ec);

            ObjGeoTransform xf;
            xf.enabled = anchor.valid;
            xf.yaw_rad = anchor.yawGridRad;

            // Vertices are rotated into UTM-grid axes and recentred horizontally on their
            // centroid when georeferenced; `c` is that centroid (rotated frame, c[2] == 0),
            // added to the .xyz anchor. Vertically the lowest vertex sits at local Z = 0.
            std::array<double,3> c;
            {
                std::lock_guard<std::mutex> lock(m_gridMutex);
                c = m_grid3d.exportMeshOBJ(base, iso, colorScheme, colorBins, xf);
            }

            std::string files = objFile + " " + mtlFile;
            if (anchor.valid) {
                // ATAK renders the ground plane at Z = 0, so the .xyz altitude is pinned to zero.
                // (anchor.originAlt is still logged above for diagnostics.)
                db_tsdf::geo::writeXyzFile(xyzFile, anchor.originE + c[0], anchor.originN + c[1], 0.0);
                db_tsdf::geo::writePrjFile(prjFile, anchor.zone, anchor.north);
                files += " " + xyzFile + " " + prjFile;
            }

            const std::string zipCmd = "zip -j -q " + zipFile + " " + files;
            int rc = std::system(zipCmd.c_str());
            if (rc != 0) {
                throw std::runtime_error("zip command failed with exit code " + std::to_string(rc));
            }

            if (!productName.empty()) {
                const auto staging = m_productsDir / ("." + productName + ".part");
                try {
                    std::filesystem::copy_file(zipFile, staging);
                    std::filesystem::rename(staging, m_productsDir / productName);
                } catch (...) {
                    std::filesystem::remove(staging, ec);
                    throw;
                }
            }

            RCLCPP_INFO(this->get_logger(), "ATAK package export finished: %s (%s)", zipFile.c_str(),
                        anchor.valid ? "georeferenced" : "OBJ/MTL only");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "ATAK package export failed: %s", e.what());
        }
    });

    response->success = true;
    response->message = msg.str();
}

void TSDFNode::saveGridAtakOriginZip(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    constexpr float iso = 0.0f;

    if (!m_geoOrigin.configured) {
        response->success = false;
        response->message =
            "Geo-referenced export requires geo_origin_configured=true with the WGS-84/ENU datum "
            "used by robot_localization.";
        return;
    }

    std::string colorScheme = normalizeColorScheme(this->get_parameter("color_scheme").as_string());
    int colorBins = this->get_parameter("color_bins").as_int();
    if (colorBins < 1) colorBins = 1;
    const std::string geoReference = geoReferenceJson(latestGpsSnapshot());

    RCLCPP_INFO(this->get_logger(),
                "Exporting ATAK OBJ package (atak_mesh.obj/.mtl/.zip, scheme=%s, bins=%d, iso=%.3f)...",
                colorScheme.c_str(), colorBins, iso);

    startExport([this, colorScheme, colorBins, iso, geoReference]() {
        const std::string base = "atak_mesh";
        const std::string objFile = base + ".obj";
        const std::string mtlFile = base + ".mtl";
        const std::string zipFile = base + ".zip";
        const std::string originFile = base + ".origin.json";

        try {
            {
                std::lock_guard<std::mutex> lock(m_gridMutex);
                m_grid3d.exportMeshOBJ(base, iso, colorScheme, colorBins);
            }

            std::ofstream ofs(originFile);
            if (!ofs.is_open()) {
                throw std::runtime_error("could not open geo-reference sidecar for writing");
            }
            ofs << geoReference << '\n';
            ofs.close();

            std::filesystem::remove(zipFile);
            const std::string zipCmd = "zip -j -q " + zipFile + " " + objFile + " " + mtlFile + " " + originFile;
            int rc = std::system(zipCmd.c_str());
            if (rc != 0) {
                throw std::runtime_error("zip command failed with exit code " + std::to_string(rc));
            }

            RCLCPP_INFO(this->get_logger(), "Geo-referenced OBJ package export finished: %s", zipFile.c_str());
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Geo-referenced OBJ package export failed: %s", e.what());
        }
    });

    response->success = true;
    response->message = "Geo-referenced OBJ export queued in the background.";
}

// Returns the immutable WGS-84/ENU datum used for the map frame, plus the
// latest valid GPS sample if one has been received.
void TSDFNode::getGeoOrigin(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if (!m_geoOrigin.configured) {
        response->success = false;
        response->message =
            "No configured geo origin. Set geo_origin_configured=true to the datum used by robot_localization.";
        return;
    }

    response->success = true;
    response->message = geoReferenceJson(latestGpsSnapshot());
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<TSDFNode>("db_tsdf_node");
        rclcpp::spin(node);
    } catch (const std::exception &e) {
        std::cerr << "Error creating or running the node: " << e.what() << std::endl;
    }

    rclcpp::shutdown();
    return 0;
}
