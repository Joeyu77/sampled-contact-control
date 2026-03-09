/**
 * ================================================================================================
 * UR16e STEP1: PROBE DOWN -> HOLD CONTACT -> SPIRAL SEARCH ON PLANE (RAW BASE FORCE)
 * File: src/steps/step1_probe_press.cpp
 * Build target: step1_probe_press
 * ================================================================================================
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <atomic>
#include <csignal>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>
#include <algorithm>

using namespace ur_rtde;

static std::atomic<bool> g_running(true);

static void signal_handler(int) {
  g_running = false;
  std::cout << "\n[STOP] Signal received. Terminating safely...\n";
}

static Eigen::Matrix3d rvToMatrix(double rx, double ry, double rz) {
  Eigen::Vector3d v(rx, ry, rz);
  double a = v.norm();
  if (a < 1e-12) return Eigen::Matrix3d::Identity();
  Eigen::Vector3d axis = v / a;
  return Eigen::AngleAxisd(a, axis).toRotationMatrix();
}

static inline double clamp(double x, double lo, double hi) {
  return std::max(lo, std::min(hi, x));
}

struct Params {
  // Connection
  std::string ip = "192.168.7.10";

  // Timing
  double dt = 0.008;                 // 125 Hz
  int    zero_wait_ms = 1000;

  // Probe down
  double probe_speed_mps = 0.0025;   // 2.5 mm/s
  double max_probe_travel_m = 0.050; // 50 mm
  double contact_N = 2.0;            // contact detect threshold on press = -Fz_base_raw

  // Hold contact (force control in Z)
  double hold_N = 3.0;              // target press force during search
  double hold_Kp_z = 0.00035;       // m/N (position adjust per force error)
  double hold_Ki_z = 0.00008;       // m/(N*s)
  double hold_int_lim_m = 0.004;    // integral clamp (m)
  double hold_z_step_lim_m = 0.0006;// per-cycle z adjust clamp (m)

  // Spiral search on plane
  double search_total_time_s = 20.0;
  double max_radius_m = 0.012;      // 12 mm radius
  double radial_speed_mps = 0.0005; // radius growth rate
  double omega_radps = 2.2;         // angular speed

  // Safety
  double max_allow_press_N = 25.0;  // hard stop if press too large
  double max_xy_step_m = 0.0012;    // per-cycle xy step clamp
  double servo_lookahead = 0.1;
  double servo_gain = 300.0;

  // Motion primitive
  bool use_servoL = true;           // true: servoL pose, false: speedL
};

static Eigen::Vector3d getForceBaseRaw(RTDEReceiveInterface& rx) {
  std::vector<double> ft = rx.getActualTCPForce();   // [Fx,Fy,Fz,Tx,Ty,Tz] in TCP frame
  std::vector<double> tcp = rx.getActualTCPPose();   // [x,y,z,rx,ry,rz] base pose with rotvec

  Eigen::Vector3d F_tcp(ft[0], ft[1], ft[2]);
  Eigen::Matrix3d R = rvToMatrix(tcp[3], tcp[4], tcp[5]); // base->tcp rotation
  Eigen::Vector3d F_base = R * F_tcp; // tcp->base
  return F_base;
}

static void printPose(const std::vector<double>& p) {
  std::cout << std::fixed << std::setprecision(6);
  std::cout << "[" << p[0] << ", " << p[1] << ", " << p[2] << ", "
            << p[3] << ", " << p[4] << ", " << p[5] << "]";
}

int main() {
  std::signal(SIGINT, signal_handler);
  Params pm;

  try {
    RTDEReceiveInterface rx(pm.ip);
    RTDEControlInterface tx(pm.ip);

    std::cout << "=============================\n";
    std::cout << "UR16e STEP1 PROBE + HOLD + SPIRAL SEARCH\n";
    std::cout << "=============================\n";

    std::cout << "[INFO] zeroFtSensor in " << (pm.zero_wait_ms/1000.0) << "s, hands off.\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(pm.zero_wait_ms));
    tx.zeroFtSensor();
    std::this_thread::sleep_for(std::chrono::milliseconds(400));

    std::vector<double> p0 = rx.getActualTCPPose();
    std::cout << "[INFO] Start pose captured.\n";
    std::cout << "P0 = "; printPose(p0); std::cout << "\n";

    // ------------------------------------------------------------------
    // Phase 1: Probe down along Base -Z until contact
    // ------------------------------------------------------------------
    std::cout << "[STEP] Probing down along -Z (Base)...\n";

    std::vector<double> p_cmd = p0;
    double z_start = p0[2];
    bool contact = false;

    while (g_running) {
      auto t0 = std::chrono::steady_clock::now();

      Eigen::Vector3d F_base_raw = getForceBaseRaw(rx);
      double press = -F_base_raw.z(); // positive when pressing downward on surface

      // Safety: max travel
      double travel = (z_start - p_cmd[2]);
      if (travel > pm.max_probe_travel_m) {
        std::cout << "[STOP] Max probe travel reached.\n";
        break;
      }

      // Contact detect
      if (press > pm.contact_N) {
        contact = true;
        std::cout << "[STOP] Contact reached (RAW Base).\n";
        break;
      }

      // Move down a little
      p_cmd[2] -= pm.probe_speed_mps * pm.dt;

      if (pm.use_servoL) {
        tx.servoL(p_cmd, 0.0, 0.0, pm.dt, pm.servo_lookahead, pm.servo_gain);
      } else {
        std::vector<double> v(6, 0.0);
        v[2] = -pm.probe_speed_mps;
        tx.speedL(v, 0.5, pm.dt);
      }

      static int cnt = 0;
      if (++cnt >= 12) {
        std::cout << "\rF_base_raw=["
                  << std::setw(7) << std::setprecision(3) << F_base_raw.x() << ", "
                  << std::setw(7) << F_base_raw.y() << ", "
                  << std::setw(7) << F_base_raw.z()
                  << "] N  press=" << std::setw(6) << press
                  << " N  travel=" << std::setw(7) << std::setprecision(3) << travel*1000.0 << " mm   " << std::flush;
        cnt = 0;
      }

      std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(pm.dt*1000)));
    }
    std::cout << "\n";

    if (!g_running) {
      tx.servoStop();
      tx.stopScript();
      return 0;
    }

    if (!contact) {
      tx.servoStop();
      tx.stopScript();
      std::cout << "[DONE] No contact, exiting.\n";
      return 0;
    }

    // Capture contact pose as plane reference
    std::vector<double> p_contact = rx.getActualTCPPose();
    std::cout << "[INFO] Contact pose captured.\n";
    std::cout << "P_contact = "; printPose(p_contact); std::cout << "\n";

    // ------------------------------------------------------------------
    // Phase 2: Hold contact force in Z while doing XY spiral search
    // ------------------------------------------------------------------
    std::cout << "[STEP] Holding contact and starting spiral search on plane...\n";

    double t = 0.0;
    double iz = 0.0; // integral term in meters
    double x0 = p_contact[0];
    double y0 = p_contact[1];
    double z_ref = p_contact[2];

    std::vector<double> p_sp = p_contact; // setpoint pose for servoL

    while (g_running && t < pm.search_total_time_s) {
      auto t0 = std::chrono::steady_clock::now();

      Eigen::Vector3d F_base_raw = getForceBaseRaw(rx);
      double press = -F_base_raw.z();

      // Hard safety
      if (press > pm.max_allow_press_N) {
        std::cout << "\n[STOP] Press too large: " << press << " N\n";
        break;
      }

      // Spiral target in XY
      double r = clamp(pm.radial_speed_mps * t, 0.0, pm.max_radius_m);
      double th = pm.omega_radps * t;
      double x_t = x0 + r * std::cos(th);
      double y_t = y0 + r * std::sin(th);

      // Limit per-step XY change
      double dx = x_t - p_sp[0];
      double dy = y_t - p_sp[1];
      double dxy = std::sqrt(dx*dx + dy*dy);
      if (dxy > pm.max_xy_step_m) {
        double s = pm.max_xy_step_m / dxy;
        x_t = p_sp[0] + s * dx;
        y_t = p_sp[1] + s * dy;
      }

      // Z force hold: PI on (hold_N - press) -> adjust z
      double e = (pm.hold_N - press); // N
      iz += pm.hold_Ki_z * e * pm.dt;
      iz = clamp(iz, -pm.hold_int_lim_m, pm.hold_int_lim_m);

      double dz = pm.hold_Kp_z * e + iz; // meters
      dz = clamp(dz, -pm.hold_z_step_lim_m, pm.hold_z_step_lim_m);

      // If press too small, go down; if press too large, go up
      double z_t = z_ref - dz; // minus: positive e means press too small -> dz positive -> go down

      // Compose command
      p_sp[0] = x_t;
      p_sp[1] = y_t;
      p_sp[2] = z_t;

      // Keep orientation fixed at contact
      p_sp[3] = p_contact[3];
      p_sp[4] = p_contact[4];
      p_sp[5] = p_contact[5];

      // Send
      tx.servoL(p_sp, 0.0, 0.0, pm.dt, pm.servo_lookahead, pm.servo_gain);

      static int cnt = 0;
      if (++cnt >= 10) {
        std::cout << "\rpress=" << std::fixed << std::setprecision(3) << std::setw(6) << press << " N"
                  << "  r=" << std::setw(6) << (r*1000.0) << " mm"
                  << "  xy=(" << std::setw(7) << p_sp[0] << "," << std::setw(7) << p_sp[1] << ")"
                  << "  z=" << std::setw(7) << p_sp[2]
                  << "        " << std::flush;
        cnt = 0;
      }

      t += pm.dt;
      std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(pm.dt*1000)));
    }

    std::cout << "\n[STEP] Returning to start pose...\n";
    tx.servoStop();
    tx.moveL(p0, 0.15, 0.3);
    tx.stopScript();

    std::cout << "[DONE]\n";
    return 0;

  } catch (const std::exception& e) {
    std::cerr << "CRITICAL ERROR: " << e.what() << "\n";
    return 1;
  }
}