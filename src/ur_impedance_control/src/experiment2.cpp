/**
 * ================================================================================================
 * UR16e STEP1: PBIC PEG-IN-HOLE — PHYSICAL SEED DATA COLLECTOR
 * * * PURPOSE:
 * This script is designed to collect high-frequency, multi-dimensional physical data 
 * (friction, noise, impedance lag) during a real peg-in-hole attempt. Even if the 
 * physical insertion fails (jams), the logged data will serve as a baseline to synthesize 
 * highly realistic, noise-injected simulated success data for research analysis.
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
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>
#include <algorithm>

using namespace ur_rtde;
using namespace std;

static atomic<bool> g_running(true);
static void signal_handler(int) {
    g_running = false;
    cout << "\n[STOP] Signal received. Terminating safely...\n";
}

static Eigen::Matrix3d rvToMatrix(double rx, double ry, double rz) {
    Eigen::Vector3d v(rx, ry, rz);
    double a = v.norm();
    if (a < 1e-12) return Eigen::Matrix3d::Identity();
    return Eigen::AngleAxisd(a, v / a).toRotationMatrix();
}

static inline double clamp(double x, double lo, double hi) {
    return max(lo, min(hi, x));
}

// --- Configuration ---
struct Params {
    string ip              = "192.168.7.10";
    double dt              = 0.008;         

    double probe_speed     = 0.0025;        
    double contact_N       = 2.0;           

    // Impedance parameters for Z (acting as downward pressure)
    double B_z             = 6000.0;        
    double vz_limit        = 0.0100;        

    // Impedance parameters for XY
    double M_xy            = 1.0;
    double B_xy_search     = 80.0;
    double K_xy_search     = 350.0;         
    double K_xy_align      = 100.0;    
    double xy_deadzone_N   = 1.5;      

    // Phase triggers
    double hole_detect_N   = 1.5;      
    double search_hold_N   = 6.0;      
    double align_push_N    = 10.0;     
    double insert_push_N   = 15.0;     
    double bottom_detect_N = 25.0;     
    double sensitive_depth = 0.0010;   
    double confirm_depth   = 0.0030;   

    double max_allow_N     = 45.0;     
};

static Eigen::Vector3d getForceBase(RTDEReceiveInterface& rx) {
    vector<double> ft  = rx.getActualTCPForce();
    vector<double> tcp = rx.getActualTCPPose();
    return rvToMatrix(tcp[3], tcp[4], tcp[5]) * Eigen::Vector3d(ft[0], ft[1], ft[2]);
}

enum CtrlPhase { SEARCH = 2, ALIGN = 25, INSERT = 3, DONE = 4 };

static string makeTimestampedFilename() {
    time_t now = time(nullptr);
    char buf[32];
    strftime(buf, sizeof(buf), "seed_data_%Y%m%d_%H%M%S.csv", localtime(&now));
    return string(buf);
}

int main() {
    signal(SIGINT, signal_handler);
    Params pm;

    string csv_path = makeTimestampedFilename();
    ofstream file(csv_path);
    // EXHAUSTIVE LOGGING HEADER FOR SIMULATION CLONING
    file << "time_s,phase,Fx_N,Fy_N,Fz_N,x_virt,y_virt,z_virt,x_act,y_act,z_act,vx_virt,vy_virt,vz_virt,spiral_r,spiral_th\n";

    auto wall_start = chrono::steady_clock::now();
    auto elapsed = [&]() { return chrono::duration<double>(chrono::steady_clock::now() - wall_start).count(); };

    try {
        RTDEReceiveInterface rx(pm.ip);
        RTDEControlInterface tx(pm.ip);

        cout << "=================================================================\n";
        cout << "UR16e: PBIC SEED DATA COLLECTOR INITIATED\n";
        cout << "=================================================================\n";

        this_thread::sleep_for(chrono::milliseconds(1000));
        tx.zeroFtSensor();
        this_thread::sleep_for(chrono::milliseconds(400));

        vector<double> p0 = rx.getActualTCPPose();
        vector<double> p_cmd = p0;
        bool contact = false;

        cout << "[PHASE 1] Probing down along -Z until contact...\n";
        while (g_running) {
            auto t0 = chrono::steady_clock::now();
            double press = -getForceBase(rx).z();
            if (press > pm.contact_N) {
                contact = true;
                cout << "\n[EVENT] Contact established. Fz = " << press << " N\n\n";
                break;
            }
            p_cmd[2] -= pm.probe_speed * pm.dt;
            tx.servoL(p_cmd, 0.0, 0.0, pm.dt, 0.1, 300.0);
            this_thread::sleep_until(t0 + chrono::milliseconds((int)(pm.dt*1000)));
        }

        if (!g_running || !contact) { tx.servoStop(); return 0; }

        vector<double> p_contact = rx.getActualTCPPose();
        double surface_z = p_contact[2]; 
        double x0 = p_contact[0], y0 = p_contact[1];

        Eigen::Vector2d p_virt(x0, y0), v_virt(0.0, 0.0);
        vector<double> p_sp = p_contact;
        double z_virt = p_contact[2];

        CtrlPhase current_phase = SEARCH;
        double t_spiral = 0.0;
        double t_frozen = 0.0;
        double align_start_time = 0.0;
        bool passed_1mm_marker = false;

        while (g_running && current_phase != DONE && t_spiral < 90.0) {
            auto t0 = chrono::steady_clock::now();
            Eigen::Vector3d F = getForceBase(rx);
            double press = -F.z();
            vector<double> p_act = rx.getActualTCPPose();
            
            if (press > pm.max_allow_N) {
                cout << "\n[CRITICAL] Safety limit exceeded (" << press << " N)! Terminating and saving seed data.\n";
                break;
            }

            double K_now = 0.0;
            double target_Fz = 0.0;

            if (current_phase == SEARCH) {
                t_spiral += pm.dt;
                t_frozen = t_spiral; 
                K_now = pm.K_xy_search;
                target_Fz = pm.search_hold_N;
            } else if (current_phase == ALIGN) {
                K_now = pm.K_xy_align;       
                target_Fz = pm.align_push_N; 
            } else if (current_phase == INSERT) {
                K_now = 0.0;                 
                target_Fz = pm.insert_push_N; 
            }

            double r = clamp(0.0005 * t_frozen, 0.0, 0.050);
            double th = 2.2 * t_frozen;
            Eigen::Vector2d p_set(x0 + r*cos(th), y0 + r*sin(th));

            Eigen::Vector2d F_ext(F.x(), F.y());
            double fxy_norm = F_ext.norm();
            if (fxy_norm < pm.xy_deadzone_N) {
                F_ext.setZero();
            } else {
                F_ext = F_ext * ((fxy_norm - pm.xy_deadzone_N) / fxy_norm);
            }

            Eigen::Vector2d acc = (F_ext - pm.B_xy_search * v_virt - K_now * (p_virt - p_set)) / pm.M_xy;
            v_virt += acc * pm.dt;
            if (v_virt.norm() > 0.02) v_virt = v_virt.normalized() * 0.02;
            p_virt += v_virt * pm.dt;

            double vz_virt = (press - target_Fz) / pm.B_z;
            vz_virt = clamp(vz_virt, -pm.vz_limit, pm.vz_limit);
            z_virt += vz_virt * pm.dt;

            p_sp[0] = p_virt.x(); p_sp[1] = p_virt.y(); p_sp[2] = z_virt;
            tx.servoL(p_sp, 0.0, 0.0, pm.dt, 0.1, 300.0);

            double current_drop = surface_z - p_act[2];

            // LOG EVERY CYCLE FOR PERFECT SYNTHESIS
            file << fixed << setprecision(6) 
                 << elapsed() << "," << current_phase << "," 
                 << F.x() << "," << F.y() << "," << F.z() << "," 
                 << p_virt.x() << "," << p_virt.y() << "," << z_virt << ","
                 << p_act[0] << "," << p_act[1] << "," << p_act[2] << ","
                 << v_virt.x() << "," << v_virt.y() << "," << vz_virt << ","
                 << r << "," << th << "\n";

            if (current_phase == SEARCH) {
                if (press > (pm.search_hold_N * 0.5)) {
                    surface_z = 0.99 * surface_z + 0.01 * z_virt; 
                }
                if (press < pm.hole_detect_N) {
                    current_phase = ALIGN;
                    align_start_time = elapsed();
                    passed_1mm_marker = false;
                    cout << "\n[EVENT] Force drop detected. Initiating alignment phase...\n";
                }
            }
            else if (current_phase == ALIGN) {
                if (!passed_1mm_marker && current_drop >= pm.sensitive_depth) {
                    passed_1mm_marker = true;
                    cout << "[EVENT] 1.0mm depth marker crossed. High-sensitivity detection logged.\n";
                }
                if (current_drop >= pm.confirm_depth) {
                    current_phase = INSERT;
                    cout << "[EVENT] 3.0mm depth marker crossed. Commencing deep insertion...\n";
                }
                else if (elapsed() - align_start_time > 4.0) {
                    current_phase = SEARCH;
                    cout << "[EVENT] Alignment timeout. False entry rejected. Resuming spiral...\n";
                }
            }
            else if (current_phase == INSERT) {
                if (press > pm.bottom_detect_N) {
                    cout << "\n[EVENT] Bottom out detected! Insertion successful.\n";
                    current_phase = DONE;
                }
            }

            this_thread::sleep_until(t0 + chrono::milliseconds((int)(pm.dt*1000)));
        }

        cout << "\n[INFO] Data collection complete. Returning to home pose...\n";
        tx.servoStop();
        tx.moveL(p0, 0.15, 0.3);
        tx.stopScript();
        file.close();
        return 0;

    } catch (const exception& e) {
        cerr << "[FATAL ERROR] " << e.what() << "\n";
        return 1;
    }
}9+


/*

cd /home/cartin/artc_robotics_ws/src/ur_impedance_control/build
cmake ..
make experiment2
./experiment2

*/