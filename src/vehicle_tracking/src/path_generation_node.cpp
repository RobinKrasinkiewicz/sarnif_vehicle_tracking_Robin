#include <chrono>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <iomanip>
#include <sstream>

#include <GeographicLib/LocalCartesian.hpp>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float64.hpp>

#include <vehicle_tracking/path_math.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#ifdef VEHICLE_TRACKING_HAS_FOXGLOVE_MSGS
#include <foxglove_msgs/msg/geo_json.hpp>
#endif

// Generates the moving tracking target for the aircraft. The node consumes GV
// odometry/GPS and PX4 aircraft position, expresses the aircraft in a
// GV-relative frame, then publishes a NavSatFix lookahead point on a sine-wave
// sweep path. vehicle_tracking_node turns that point into a PX4 course command.
class PathGeneration : public rclcpp::Node
{
public:
  PathGeneration()
  : Node("path_generation")
  {
    // Parameters controlling path geometry, integration rate, and debug output.
    rate_hz_ = declare_parameter<double>("rate_hz", rate_hz_);
    spatial_wavelength_m_ = declare_parameter<double>("spatial_wavelength_m", spatial_wavelength_m_);
    cruise_speed_mps_ = declare_parameter<double>("cruise_speed_mps", cruise_speed_mps_);
    sine_geojson_half_span_m_ = declare_parameter<double>("sine_geojson_half_span_m", sine_geojson_half_span_m_);
    sine_geojson_step_m_ = declare_parameter<double>("sine_geojson_step_m", sine_geojson_step_m_);
    target_state_reset_dist_m_ = declare_parameter<double>("target_state_reset_dist_m", target_state_reset_dist_m_);


    // PX4 bridge topics are usually best-effort. The local GV simulator can use
    // default reliable QoS because it is entirely inside ROS 2.
    auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(10));
    px4_qos.best_effort();
    gv_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/gv/odom", 10, std::bind(&PathGeneration::gvOdomCallback, this, std::placeholders::_1));
    gv_navsat_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/gv/navsat", 10, std::bind(&PathGeneration::gvNavSatCallback, this, std::placeholders::_1));
    plane_global_pos_sub_ = create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
      "/fmu/out/vehicle_global_position", px4_qos, std::bind(&PathGeneration::planeGlobalPositionCallback, this, std::placeholders::_1));
    plane_local_pos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", px4_qos, std::bind(&PathGeneration::planeLocalPositionCallback, this, std::placeholders::_1));

    // Main output plus debug streams used by Foxglove and the processing
    // scripts. The aircraft only needs /path/lookahead_navsat.
    lookahead_navsat_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/path/lookahead_navsat", 10);
    plane_navsat_debug_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/path/debug/plane_navsat", 10);
    base_amplitude_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/base_amplitude_m", 10);
    gv_local_x_error_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/gv_local_x_error_m", 10);
    gv_local_y_error_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/gv_local_y_error_m", 10);
    uav_gv_local_x_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/uav_gv_local_x_m", 10);
    uav_gv_local_y_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/uav_gv_local_y_m", 10);
    target_gv_local_x_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_gv_local_x_m", 10);
    target_gv_local_y_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_gv_local_y_m", 10);
    phase_deg_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/phase_estimate_deg", 10);
    target_local_x_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_local_x_m", 10);
    target_local_y_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_local_y_m", 10);
    target_phase_deg_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_phase_deg", 10);
    target_x_rel_dot_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_x_rel_dot_mps", 10);
    target_xt_dot_abs_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_xt_dot_abs_mps", 10);
    target_yt_dot_debug_pub_ = create_publisher<std_msgs::msg::Float64>("/path/debug/target_yt_dot_mps", 10);
#ifdef VEHICLE_TRACKING_HAS_FOXGLOVE_MSGS
    sine_wave_geojson_pub_ = create_publisher<foxglove_msgs::msg::GeoJSON>("/path/debug/sine_wave_geojson", 10);
#endif

    // Timer to update path at specified rate (independent of incoming vehicle updates)
    setTimerFromRate(rate_hz_);

  }
  
private:
    void publishSineWaveGeoJson(
      const GvFrame& gv_frame,
      const Vec2& plane_pos_local,
      const Vec2& lookahead_local,
      double amplitude_m,
      double wavenumber_rad_m,
      double phase_offset_rad)
    {
#ifdef VEHICLE_TRACKING_HAS_FOXGLOVE_MSGS
      if (!sine_wave_geojson_pub_) {
        return;
      }

      // Publish a geographic LineString for Foxglove so the current sine path
      // and lookahead point can be inspected on a map.
      const double half_span = std::max(20.0, sine_geojson_half_span_m_);
      const double sample_step = std::max(0.5, sine_geojson_step_m_);
      const double x_start = plane_pos_local.x - half_span;
      const double x_end = plane_pos_local.x + half_span;

      std::ostringstream json;
      json << std::fixed << std::setprecision(7);
      json << "{\"type\":\"FeatureCollection\",\"features\":[";
      json << "{\"type\":\"Feature\",\"properties\":{";
      json << "\"name\":\"desired_sine_path\",";
      json << "\"amplitude_m\":" << amplitude_m << ",";
      json << "\"wavenumber_rad_m\":" << wavenumber_rad_m << ",";
      json << "\"phase_rad\":" << phase_offset_rad;
      json << "},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[";

      bool first_point = true;
      for (double x = x_start; x <= x_end + 1e-9; x += sample_step) {
        const double y = amplitude_m * std::sin(wavenumber_rad_m * x + phase_offset_rad);
        const Vec2 p_global = gvLocalToGlobal({x, y}, gv_frame);

        double lat = 0.0;
        double lon = 0.0;
        double alt = 0.0;
        local_cart_.Reverse(p_global.x, p_global.y, 0.0, lat, lon, alt);
        (void)alt;

        if (!first_point) {
          json << ",";
        }
        first_point = false;
        json << "[" << lon << "," << lat << "]";
      }

      const Vec2 lookahead_global = gvLocalToGlobal(lookahead_local, gv_frame);
      double lookahead_lat = 0.0;
      double lookahead_lon = 0.0;
      double lookahead_alt = 0.0;
      local_cart_.Reverse(
        lookahead_global.x,
        lookahead_global.y,
        0.0,
        lookahead_lat,
        lookahead_lon,
        lookahead_alt);
      (void)lookahead_alt;

      json << "]}},";
      json << "{\"type\":\"Feature\",\"properties\":{\"name\":\"lookahead_point\"},";
      json << "\"geometry\":{\"type\":\"Point\",\"coordinates\":[";
      json << lookahead_lon << "," << lookahead_lat;
      json << "]}}]}";

      foxglove_msgs::msg::GeoJSON msg{};
      msg.geojson = json.str();
      sine_wave_geojson_pub_->publish(msg);
#else
      (void)gv_frame;
      (void)plane_pos_local;
      (void)lookahead_local;
      (void)amplitude_m;
      (void)wavenumber_rad_m;
      (void)phase_offset_rad;
#endif
    }

    void setTimerFromRate(double rate_hz)
    {
      const double safe_rate = std::max(1e-3, rate_hz);
      auto period = std::chrono::duration<double>(1.0 / safe_rate);
      timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&PathGeneration::updatePath, this));
    }

    void updatePath(){
        if (!have_gv_fix_ || !have_gv_odom_ || !have_plane_global_ || !have_plane_local_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "Waiting for required inputs (gv_fix=%d gv_odom=%d plane_global=%d plane_local=%d)",
            have_gv_fix_,
            have_gv_odom_,
            have_plane_global_,
            have_plane_local_);
          return;
        }

        // Integrate the target point using wall-clock delta time. dt is capped
        // later so a debugger pause or scheduler delay does not jump the target
        // far downrange in one update.
        const int64_t now_ns = now().nanoseconds();
        double dt_s = 0.0;
        if (have_prev_target_time_) {
          const int64_t dt_ns = now_ns - prev_target_time_ns_;
          if (dt_ns > 0) {
            dt_s = static_cast<double>(dt_ns) * 1e-9;
          }
        }
        prev_target_time_ns_ = now_ns;
        have_prev_target_time_ = true;

        double gv_x, gv_y, gv_z;
        local_cart_.Forward(ground_vehicle_state_.latitude, ground_vehicle_state_.longitude, 0.0, gv_x, gv_y, gv_z);
        RCLCPP_INFO(get_logger(), "GV local position ENU: x=%.2f m, y=%.2f m", gv_x, gv_y);

        double plane_x, plane_y, plane_z;
        local_cart_.Forward(plane_state_.latitude, plane_state_.longitude, plane_state_.altitude, plane_x, plane_y, plane_z);
        RCLCPP_INFO(get_logger(), "Plane local position ENU: x=%.2f m, y=%.2f m", plane_x, plane_y);
        Vec2 plane_pos_global(plane_x, plane_y);

        // The path is easiest to define in the GV frame: local x is along the
        // GV heading and local y is the desired lateral sweep offset.
        GvFrame gv_frame = buildGvFrame(
          gv_x,
          gv_y,
          ground_vehicle_state_.heading,
          lead_dist_m_);

        Vec2 plane_pos_local = globalToGvLocal(plane_pos_global, gv_frame);
        RCLCPP_INFO(get_logger(), "Plane local position GV frame: x=%.2f m, y=%.2f m", plane_pos_local.x, plane_pos_local.y);

        const double gv_speed_safe_mps = std::max(1e-3, ground_vehicle_state_.speed);
        const double spatial_wavelength_safe_m = std::max(1e-3, spatial_wavelength_m_);
        const double effective_period_s = spatial_wavelength_safe_m / gv_speed_safe_mps;
        const double spatial_angular_freq_rad_m = 2.0 * M_PI / spatial_wavelength_safe_m;
        const double speed_ratio = std::max(0.0, cruise_speed_mps_) / gv_speed_safe_mps;

        // Choose amplitude so aircraft path length per wavelength matches the
        // available aircraft/GV speed ratio. Faster aircraft produce wider
        // sweeps; equal-or-slower aircraft collapse to a straight path.
        const double a_prime = solveAmplitude(speed_ratio);
        const double amplitude_m = (a_prime * spatial_wavelength_safe_m) / (2.0 * M_PI);
      
        RCLCPP_INFO(
          get_logger(),
          "Generated path amplitude: %.2f m, effective period: %.2f s (x_err=%.2f m)",
          amplitude_m,
          effective_period_s,
          plane_pos_local.x);
    
        // Spatial sine wave: y = A * sin(k*x + phi0), where x is along-track
        // distance, A is amplitude, k is spatial frequency, and phi0 is chosen
        // so the integrated target remains on the current sine geometry.

        const auto wrap_0_2pi = [](double a) {
          double w = std::fmod(a, 2.0 * M_PI);
          if (w < 0.0) {
            w += 2.0 * M_PI;
          }
          return w;
        };

        if (have_target_state_) {
          // Reinitialize if the integrated target becomes invalid or is far
          // from the aircraft. This prevents a stale target after topic resets.
          const double target_err_x = target_pos_local_.x - plane_pos_local.x;
          if (!std::isfinite(target_pos_local_.x) ||
              !std::isfinite(target_pos_local_.y) ||
              std::abs(target_err_x) > target_state_reset_dist_m_) {
            RCLCPP_WARN(
              get_logger(),
              "Resetting target state (target_local_x=%.2f plane_local_x=%.2f).",
              target_pos_local_.x,
              plane_pos_local.x);
            have_target_state_ = false;
            have_prev_target_time_ = false;
            dt_s = 0.0;
          }
        }

        if (!have_target_state_) {
          if (!did_startup_anchor_init_) {
            // One-time startup anchor: target begins exactly at GV frame origin.
            target_pos_local_ = {0.0, 0.0};
            target_phase_rad_ = 0.0;
            did_startup_anchor_init_ = true;
          } else {
            // Subsequent safety resets reinitialize near current aircraft position.
            target_pos_local_ = plane_pos_local;
            target_phase_rad_ = wrap_0_2pi(spatial_angular_freq_rad_m * target_pos_local_.x);
          }
          have_target_state_ = true;
        } else if (dt_s > 1e-6) {
          const double dt_limited_s = std::min(dt_s, 1.0);
          const double a_prime = spatial_angular_freq_rad_m * amplitude_m;
          const double yprime = a_prime * std::cos(target_phase_rad_);

          // Move the target along the sine curve at aircraft cruise speed, then
          // subtract GV speed to express the target's x motion in the GV frame.
          const double xt_dot_abs_mps =
            std::max(0.0, cruise_speed_mps_) / std::sqrt(1.0 + yprime * yprime);
          const double x_rel_dot_mps = xt_dot_abs_mps - ground_vehicle_state_.speed;

          target_pos_local_.x += x_rel_dot_mps * dt_limited_s;
          target_phase_rad_ = wrap_0_2pi(
            target_phase_rad_ + spatial_angular_freq_rad_m * xt_dot_abs_mps * dt_limited_s);
        }

        // Keep target on the current sine geometry even while A changes with GV speed.
        target_pos_local_.y = amplitude_m * std::sin(target_phase_rad_);

        const Vec2 target_local = target_pos_local_;
        const Vec2 target_global = gvLocalToGlobal(target_local, gv_frame);

        // This phase offset is only used for visualization. It lets the
        // Foxglove LineString pass through the integrated target point.
        const double phase_offset_rad =
          wrap_0_2pi(target_phase_rad_ - spatial_angular_freq_rad_m * target_local.x);

        // Recompute target rates for debug from the current target phase.
        const double a_prime_dbg = spatial_angular_freq_rad_m * amplitude_m;
        const double yprime_dbg = a_prime_dbg * std::cos(target_phase_rad_);
        const double xt_dot_abs_dbg_mps =
          std::max(0.0, cruise_speed_mps_) / std::sqrt(1.0 + yprime_dbg * yprime_dbg);
        const double x_rel_dot_dbg_mps = xt_dot_abs_dbg_mps - ground_vehicle_state_.speed;
        const double yt_dot_dbg_mps = yprime_dbg * xt_dot_abs_dbg_mps;

        std_msgs::msg::Float64 base_amp_msg{};
        base_amp_msg.data = amplitude_m;
        base_amplitude_debug_pub_->publish(base_amp_msg);

        std_msgs::msg::Float64 x_err_msg{};
        x_err_msg.data = plane_pos_local.x - target_local.x;
        gv_local_x_error_debug_pub_->publish(x_err_msg);

        std_msgs::msg::Float64 y_err_msg{};
        y_err_msg.data = plane_pos_local.y - target_local.y;
        gv_local_y_error_debug_pub_->publish(y_err_msg);

        std_msgs::msg::Float64 uav_gv_x_msg{};
        uav_gv_x_msg.data = plane_pos_local.x;
        uav_gv_local_x_debug_pub_->publish(uav_gv_x_msg);

        std_msgs::msg::Float64 uav_gv_y_msg{};
        uav_gv_y_msg.data = plane_pos_local.y;
        uav_gv_local_y_debug_pub_->publish(uav_gv_y_msg);

        std_msgs::msg::Float64 target_gv_x_msg{};
        target_gv_x_msg.data = target_local.x;
        target_gv_local_x_debug_pub_->publish(target_gv_x_msg);

        std_msgs::msg::Float64 target_gv_y_msg{};
        target_gv_y_msg.data = target_local.y;
        target_gv_local_y_debug_pub_->publish(target_gv_y_msg);

        const double phase_deg = radToDeg(wrap_0_2pi(target_phase_rad_));
        std_msgs::msg::Float64 phase_deg_msg{};
        phase_deg_msg.data = phase_deg;
        phase_deg_debug_pub_->publish(phase_deg_msg);

        std_msgs::msg::Float64 target_x_msg{};
        target_x_msg.data = target_local.x;
        target_local_x_debug_pub_->publish(target_x_msg);

        std_msgs::msg::Float64 target_y_msg{};
        target_y_msg.data = target_local.y;
        target_local_y_debug_pub_->publish(target_y_msg);

        std_msgs::msg::Float64 target_phase_msg{};
        target_phase_msg.data = radToDeg(target_phase_rad_);
        target_phase_deg_debug_pub_->publish(target_phase_msg);

        std_msgs::msg::Float64 target_x_rel_dot_msg{};
        target_x_rel_dot_msg.data = x_rel_dot_dbg_mps;
        target_x_rel_dot_debug_pub_->publish(target_x_rel_dot_msg);

        std_msgs::msg::Float64 target_xt_abs_msg{};
        target_xt_abs_msg.data = xt_dot_abs_dbg_mps;
        target_xt_dot_abs_debug_pub_->publish(target_xt_abs_msg);

        std_msgs::msg::Float64 target_yt_dot_msg{};
        target_yt_dot_msg.data = yt_dot_dbg_mps;
        target_yt_dot_debug_pub_->publish(target_yt_dot_msg);

        publishSineWaveGeoJson(
          gv_frame,
          plane_pos_local,
          target_local,
          amplitude_m,
          spatial_angular_freq_rad_m,
          phase_offset_rad);

        // Convert the ENU lookahead point back to WGS84 for the tracking mode.
        double lookahead_lat = 0.0;
        double lookahead_lon = 0.0;
        double lookahead_alt = 0.0;
        local_cart_.Reverse(
          target_global.x,
          target_global.y,
          0.0,
          lookahead_lat,
          lookahead_lon,
          lookahead_alt);

        sensor_msgs::msg::NavSatFix lookahead_fix{};
        lookahead_fix.header.stamp = now();
        lookahead_fix.header.frame_id = "lookahead";
        lookahead_fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
        lookahead_fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
        lookahead_fix.latitude = lookahead_lat;
        lookahead_fix.longitude = lookahead_lon;
        lookahead_fix.altitude = lookahead_alt;
        lookahead_fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
        lookahead_navsat_pub_->publish(lookahead_fix);

        RCLCPP_INFO(
          get_logger(),
          "Integrated phase: %.1f deg (target_y=%.2f m, A=%.2f m)",
          phase_deg,
          target_local.y,
          amplitude_m);
        RCLCPP_INFO(
          get_logger(),
          "Target point: local(x=%.2f, y=%.2f) globalENU(x=%.2f, y=%.2f) lat=%.7f lon=%.7f",
          target_local.x,
          target_local.y,
          target_global.x,
          target_global.y,
          lookahead_lat,
          lookahead_lon);


      }

    void gvOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg){
        // GV odometry provides speed and heading; GPS provides absolute
        // position. Heading is the only orientation component used here.
        const auto& odom = *msg;
        ground_vehicle_state_.speed = std::hypot(odom.twist.twist.linear.x, odom.twist.twist.linear.y); 
        geometry_msgs::msg::Quaternion q = odom.pose.pose.orientation;
        ground_vehicle_state_.heading = quatToYaw(q); // radians
        have_gv_odom_ = true;
        // RCLCPP_INFO(get_logger(), "GV heading: %.2f deg", ground_vehicle_state_.heading);
    }

    void gvNavSatCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg){
        // The first valid GV fix defines the ENU tangent plane used for both GV
        // and aircraft geodetic conversions.
        const auto& fix  = *msg;
        if (fix.status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
          if (gv_lat_origin_ == 0.0 && gv_lon_origin_ == 0.0){
              gv_lat_origin_ = fix.latitude;
              gv_lon_origin_ = fix.longitude;
              RCLCPP_INFO(get_logger(), "Set GV origin to lat: %.6f deg, lon: %.6f deg", gv_lat_origin_, gv_lon_origin_);
              local_cart_.Reset(gv_lat_origin_, gv_lon_origin_);
              have_target_state_ = false;
              have_prev_target_time_ = false;
              did_startup_anchor_init_ = false;
          }
          ground_vehicle_state_.latitude = fix.latitude;
          ground_vehicle_state_.longitude = fix.longitude;
          have_gv_fix_ = true;
        }
        else{
          RCLCPP_WARN(get_logger(), "No GPS fix available, skipping update...");
        }
    }

    void planeGlobalPositionCallback(const px4_msgs::msg::VehicleGlobalPosition::SharedPtr msg){
        // Aircraft global position feeds the geodetic-to-ENU conversion. A
        // NavSat debug copy is published for plotting and bag analysis.
        const auto& global_pos = *msg;
        plane_state_.latitude = global_pos.lat;
        plane_state_.longitude = global_pos.lon;
        plane_state_.altitude = global_pos.alt;
        have_plane_global_ = true;

        sensor_msgs::msg::NavSatFix plane_fix{};
        plane_fix.header.stamp = now();
        plane_fix.header.frame_id = "plane_global_position";
        plane_fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
        plane_fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
        plane_fix.latitude = plane_state_.latitude;
        plane_fix.longitude = plane_state_.longitude;
        plane_fix.altitude = plane_state_.altitude;
        plane_fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
        plane_navsat_debug_pub_->publish(plane_fix);
      }

    void planeLocalPositionCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg){
        // Local position is currently used as a heartbeat and future source for
        // groundspeed-based path adjustments.
        const auto& local_pos = *msg;
        plane_state_.groundspeed = std::hypot(local_pos.vx, local_pos.vy);
        have_plane_local_ = true;
    }

    struct GroundVehicleState {
      double latitude;
      double longitude;
      double speed;
      double heading;
    } ground_vehicle_state_;

    struct PlaneState {
      double latitude;
      double longitude;
      double altitude;
      double groundspeed;
    } plane_state_;

    // Subscribers
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gv_odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gv_navsat_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr plane_global_pos_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr plane_local_pos_sub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr lookahead_navsat_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr plane_navsat_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr base_amplitude_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gv_local_x_error_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gv_local_y_error_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr uav_gv_local_x_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr uav_gv_local_y_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_gv_local_x_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_gv_local_y_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr phase_deg_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_local_x_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_local_y_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_phase_deg_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_x_rel_dot_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_xt_dot_abs_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_yt_dot_debug_pub_;
#ifdef VEHICLE_TRACKING_HAS_FOXGLOVE_MSGS
    rclcpp::Publisher<foxglove_msgs::msg::GeoJSON>::SharedPtr sine_wave_geojson_pub_;
#endif

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;
    double rate_hz_{20.0};


    double spatial_wavelength_m_{180.0};
    double cruise_speed_mps_{15.0};
    double sine_geojson_half_span_m_{200.0};
    double sine_geojson_step_m_{5.0};
    double gv_lat_origin_{0.0};
    double gv_lon_origin_{0.0};
    double lead_dist_m_{0.0};
    double target_state_reset_dist_m_{1000.0};
    bool have_gv_fix_{false};
    bool have_gv_odom_{false};
    bool have_plane_global_{false};
    bool have_plane_local_{false};
    bool have_prev_target_time_{false};
    int64_t prev_target_time_ns_{0};
    bool have_target_state_{false};
    Vec2 target_pos_local_{0.0, 0.0};
    double target_phase_rad_{0.0};
    bool did_startup_anchor_init_{false};

    GeographicLib::LocalCartesian local_cart_;

};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathGeneration>());
  rclcpp::shutdown();
  return 0;
}
