/**
 * ================================================================================================
 * UR16e STEP1: THE ULTIMATE PBIC PEG-IN-HOLE ASSEMBLY
 * File: src/steps/step1_probe_press.cpp
 * Build target: step1_probe_press
 * DESCRIPTION:
 * - Phase 1: Probe downward until surface contact is established (>2.0N).
 * - Phase 2: Continuous Tracking PBIC Spiral Search. The theoretical spiral expands unconditionally,
 * while the PBIC engine allows the peg to yield to chamfer forces and slide into the hole.
 * Dual robust detection (Z-drop or Force-drop) confirms hole entry.
 * - Phase 3: Zero-Stiffness PBIC Insertion. K_xy is set to 0. Peg self-centers compliantly 
 * along the hole walls until bottoming out (>15.0N).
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
  // Connection & Timing
  std::string ip = "192.168.7.10";
  double dt = 0.008;                 
  int    zero_wait_ms = 1000;

  // Phase 1: Probe Down
  double probe_speed_mps = 0.0025;   
  double contact_N = 2.0;            

  // Phase 2: Z-Axis Force Control (Hold on surface)
  double hold_N = 3.0;              
  double hold_Kp_z = 0.00035;       
  double hold_Ki_z = 0.00008;       
  double hold_int_lim_m = 0.004;    
  double hold_z_step_lim_m = 0.0010;

  // Phase 2: Spiral Reference Trajectory
  double search_total_time_s = 90.0;
  double max_radius_m = 0.050;      
  double radial_speed_mps = 0.0005; 
  double omega_radps = 2.2;         

  // Phase 2: PBIC Engine Parameters (Search Mode)
  double M_xy = 1.0;          // Mass
  double B_xy_search = 80.0;  // Damping
  double K_xy_search = 800.0; // Stiffness: High enough to track spiral, soft enough to slide into chamfer

  // Phase 2: Hole Detection Criteria (Robust Debounce)
  double hole_detect_force_N = 1.0; 
  double hole_drop_m = 0.0015;      
  int    detect_confirm_frames = 8; // ~64ms debounce to filter friction spikes

  // Phase 3: PBIC Engine Parameters (Insertion Mode)
  double K_xy_insert = 0.0;   // ZERO Stiffness! Absolute compliance to hole walls.
  double B_xy_insert = 120.0; // Higher damping to prevent aggressive bouncing inside the hole
  double insert_speed_mps = 0.002;  
  double bottom_detect_N = 15.0;    

  // Limits & Safety
  double max_allow_press_N = 25.0;  
  double max_xy_step_m = 0.0015;    
  double servo_lookahead = 0.1;
  double servo_gain = 300.0;
  bool use_servoL = true;           
};

static Eigen::Vector3d getForceBaseRaw(RTDEReceiveInterface& rx) {
  std::vector<double> ft = rx.getActualTCPForce();   
  std::vector<double> tcp = rx.getActualTCPPose();   
  Eigen::Vector3d F_tcp(ft[0], ft[1], ft[2]);
  Eigen::Matrix3d R = rvToMatrix(tcp[3], tcp[4], tcp[5]); 
  return R * F_tcp; 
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

    std::cout << "=================================================================\n";
    std::cout << "UR16e STEP1: ULTIMATE PBIC SEARCH & ZERO-STIFFNESS INSERTION\n";
    std::cout << "=================================================================\n";

    std::cout << "[INFO] zeroFtSensor in " << (pm.zero_wait_ms/1000.0) << "s, hands off.\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(pm.zero_wait_ms));
    tx.zeroFtSensor();
    std::this_thread::sleep_for(std::chrono::milliseconds(400));

    std::vector<double> p0 = rx.getActualTCPPose();
    std::cout << "[INFO] Start pose captured.\n";
    std::cout << "P0 = "; printPose(p0); std::cout << "\n";

    // ------------------------------------------------------------------
    // Phase 1: Infinite Probe Down
    // ------------------------------------------------------------------
    std::cout << "[STEP] Phase 1: Probing down along -Z until contact...\n";
    std::vector<double> p_cmd = p0;
    bool contact = false;

    while (g_running) {
      auto t0 = std::chrono::steady_clock::now();
      Eigen::Vector3d F_base_raw = getForceBaseRaw(rx);
      double press = -F_base_raw.z(); 

      if (press > pm.contact_N) {
        contact = true;
        std::cout << "[STOP] Contact confirmed. Fz: " << press << " N.\n";
        break;
      }

      p_cmd[2] -= pm.probe_speed_mps * pm.dt;
      tx.servoL(p_cmd, 0.0, 0.0, pm.dt, pm.servo_lookahead, pm.servo_gain);
      
      static int cnt = 0;
      if (++cnt >= 12) {
        std::cout << "\rProbing... Fz = " << std::fixed << std::setprecision(3) << std::setw(6) << press << " N   " << std::flush;
        cnt = 0;
      }
      std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(pm.dt*1000)));
    }
    std::cout << "\n";

    if (!g_running || !contact) { tx.servoStop(); tx.stopScript(); return 0; }
    std::vector<double> p_contact = rx.getActualTCPPose();

    // ------------------------------------------------------------------
    // Phase 2: PBIC Compliant Spiral Search
    // ------------------------------------------------------------------
    std::cout << "[STEP] Phase 2: Starting PBIC Compliant Spiral Search...\n";

    double t = 0.0;
    double iz = 0.0; 
    
    // Theoretical spiral center
    double x0 = p_contact[0];
    double y0 = p_contact[1];
    double z_ref = p_contact[2];

    // PBIC Engine states
    Eigen::Vector2d p_virt(x0, y0);
    Eigen::Vector2d v_virt(0.0, 0.0);
    std::vector<double> p_sp = p_contact; 
    
    bool hole_found = false;
    double stable_surface_z = z_ref;
    int detect_cnt = 0; 
    auto start_time = std::chrono::steady_clock::now();

    while (g_running && t < pm.search_total_time_s) {
      auto t0 = std::chrono::steady_clock::now();
      Eigen::Vector3d F_base_raw = getForceBaseRaw(rx);
      double press = -F_base_raw.z();

      if (press > pm.max_allow_press_N) {
        std::cout << "\n[CRITICAL] Safety limit exceeded! Fz: " << press << " N\n";
        break;
      }

      // 1. Generate Theoretical Spiral (Unstoppable time t)
      t += pm.dt; 
      double r = clamp(pm.radial_speed_mps * t, 0.0, pm.max_radius_m);
      double th = pm.omega_radps * t;
      Eigen::Vector2d p_set(x0 + r * std::cos(th), y0 + r * std::sin(th));

      // 2. XY PBIC Engine (Impedance Control Equation)
      Eigen::Vector2d F_ext(F_base_raw.x(), F_base_raw.y());
      // Deadband to ignore sensor noise
      if (std::abs(F_ext.x()) < 1.0) F_ext.x() = 0.0;
      if (std::abs(F_ext.y()) < 1.0) F_ext.y() = 0.0;

      // Impedance Law: M*a + B*v + K*(p_virt - p_set) = F_ext
      Eigen::Vector2d p_err = p_virt - p_set;
      Eigen::Vector2d acc = (F_ext - pm.B_xy_search * v_virt - pm.K_xy_search * p_err) / pm.M_xy;
      
      v_virt += acc * pm.dt;
      // Velocity clamp for stability
      if (v_virt.norm() > 0.02) v_virt = v_virt.normalized() * 0.02;
      p_virt += v_virt * pm.dt;

      // Ensure single-step displacement isn't violent
      double dx = p_virt.x() - p_sp[0];
      double dy = p_virt.y() - p_sp[1];
      double dxy = std::sqrt(dx*dx + dy*dy);
      if (dxy > pm.max_xy_step_m) {
        p_virt.x() = p_sp[0] + (pm.max_xy_step_m / dxy) * dx;
        p_virt.y() = p_sp[1] + (pm.max_xy_step_m / dxy) * dy;
      }

      // 3. Z-Axis PI Force Control
      double e = (pm.hold_N - press); 
      iz += pm.hold_Ki_z * e * pm.dt;
      iz = clamp(iz, -pm.hold_int_lim_m, pm.hold_int_lim_m);
      double dz = pm.hold_Kp_z * e + iz; 
      dz = clamp(dz, -pm.hold_z_step_lim_m, pm.hold_z_step_lim_m);
      double z_t = z_ref - dz; 

      // 4. Send Command
      p_sp[0] = p_virt.x();
      p_sp[1] = p_virt.y();
      p_sp[2] = z_t;
      tx.servoL(p_sp, 0.0, 0.0, pm.dt, pm.servo_lookahead, pm.servo_gain);

      // 5. Robust Hole Detection (Drop or Loss of Support)
      auto current_time = std::chrono::steady_clock::now();
      double elapsed_s = std::chrono::duration<double>(current_time - start_time).count();

      if (elapsed_s > 1.5) { 
          if (elapsed_s < 1.5 + pm.dt * 2) stable_surface_z = z_t; 
          double current_drop = stable_surface_z - z_t;
          
          if (current_drop > pm.hole_drop_m || press < pm.hole_detect_force_N) {
              detect_cnt++; 
              if (detect_cnt >= pm.detect_confirm_frames) {
                  hole_found = true;
                  std::cout << "\n[SUCCESS] Hole Identified! Z-Drop: " << current_drop * 1000.0 
                            << "mm, Fz: " << press << "N.\n";
                  break;
              }
          } else {
              detect_cnt = 0; 
          }
      }

      static int cnt = 0;
      if (++cnt >= 10) {
        std::cout << "\r[SEARCH] Fz:" << std::fixed << std::setprecision(2) << std::setw(5) << press << "N"
                  << " | Rad:" << std::setw(5) << r*1000.0 << "mm"
                  << " | PBIC Offset:" << std::setw(5) << p_err.norm()*1000.0 << "mm"
                  << " | Chk:" << detect_cnt << "/" << pm.detect_confirm_frames
                  << "   " << std::flush;
        cnt = 0;
      }
      std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(pm.dt*1000)));
    }

    if (!g_running) { tx.servoStop(); tx.stopScript(); return 0; }

    // ------------------------------------------------------------------
    // Phase 3: ZERO-STIFFNESS PBIC INSERTION
    // ------------------------------------------------------------------
    if (hole_found) {
        std::cout << "[STEP] Phase 3: PBIC Zero-Stiffness Insertion Engaged...\n";
        
        // Reset virtual velocity for clean phase transition
        v_virt = Eigen::Vector2d(0.0, 0.0);
        
        while (g_running) {
            auto t0 = std::chrono::steady_clock::now();
            Eigen::Vector3d F = getForceBaseRaw(rx);
            double current_press = -F.z();

            if (current_press > pm.bottom_detect_N) {
                std::cout << "\n[DONE] Insertion Complete! Bottomed out at Fz: " << current_press << " N.\n";
                break; 
            }
            if (current_press > pm.max_allow_press_N) {
                std::cout << "\n[CRITICAL] Safety limit exceeded during insertion. Fz: " << current_press << " N\n";
                break;
            }

            // Continuous rigid downward motion
            p_sp[2] -= pm.insert_speed_mps * pm.dt;

            // --- PBIC Engine (Pure Compliance Mode: K = 0) ---
            Eigen::Vector2d F_ext(F.x(), F.y());
            if (std::abs(F_ext.x()) < 1.0) F_ext.x() = 0.0;
            if (std::abs(F_ext.y()) < 1.0) F_ext.y() = 0.0;

            // Equation: M*a + B*v + 0 = F_ext (Absolute compliance to hole walls)
            Eigen::Vector2d acc = (F_ext - pm.B_xy_insert * v_virt) / pm.M_xy;
            v_virt += acc * pm.dt;
            if (v_virt.norm() > 0.015) v_virt = v_virt.normalized() * 0.015; 
            p_virt += v_virt * pm.dt;

            p_sp[0] = p_virt.x();
            p_sp[1] = p_virt.y();

            tx.servoL(p_sp, 0.0, 0.0, pm.dt, pm.servo_lookahead, pm.servo_gain);
            
            static int ins_cnt = 0;
            if (++ins_cnt >= 10) {
                std::cout << "\r[INSERT] Depth Fz: " << std::setw(6) << current_press << " N | Compliant XY Shift: " 
                          << std::setprecision(2) << (p_virt - Eigen::Vector2d(x0, y0)).norm()*1000.0 << " mm   " << std::flush;
                ins_cnt = 0;
            }
            std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(pm.dt*1000)));
        }
    } else {
        std::cout << "\n[WARNING] Hole not found within search limit.\n";
    }

    std::cout << "\n[STEP] Task Finished. Returning to safe pose...\n";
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

/*

cd ~/artc_robotics_ws/build
make -j4
./ur16e_spiral_insertion
*/