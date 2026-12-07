/**
 * Experiment 0: Sensor Zeroing Protocol Validation
 * 
 * Purpose:
 *   - Measure F/T bias BEFORE and AFTER zeroFtSensor() at 3 different poses
 *   - Quantify noise floor (std, peak-to-peak) to determine deadzone F_th
 *   - Output: CSV file for Python plotting
 * 
 * Output file: sensor_zeroing_data.csv
 * Columns: timestamp_ms, pose, phase, Fx, Fy, Fz, Tx, Ty, Tz
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <fstream>
#include <thread>
#include <vector>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <chrono>
#include <string>

using namespace ur_rtde;

// ─── Config ───────────────────────────────────────────────────────────────────
const std::string ROBOT_IP    = "192.168.7.10";
const std::string OUTPUT_FILE = "sensor_zeroing_data.csv";
const int    N_SAMPLES        = 500;   // samples per phase
const int    SAMPLE_INTERVAL_MS = 8;  // ~125 Hz

// ─── Helper: compute statistics ───────────────────────────────────────────────
struct Stats {
    double mean, std_dev, min_val, max_val, peak_to_peak;
};

Stats computeStats(const std::vector<double>& data) {
    double sum = std::accumulate(data.begin(), data.end(), 0.0);
    double mean = sum / data.size();
    double sq_sum = 0;
    for (double x : data) sq_sum += (x - mean) * (x - mean);
    double std_dev = std::sqrt(sq_sum / data.size());
    double min_val = *std::min_element(data.begin(), data.end());
    double max_val = *std::max_element(data.begin(), data.end());
    return {mean, std_dev, min_val, max_val, std::abs(max_val - min_val)};
}

// ─── Helper: print stats ──────────────────────────────────────────────────────
void printStats(const std::string& label, const Stats& s) {
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "  [" << label << "]"
              << "  mean=" << std::setw(8) << s.mean
              << "  std="  << std::setw(7) << s.std_dev
              << "  p2p="  << std::setw(7) << s.peak_to_peak
              << "  [" << s.min_val << ", " << s.max_val << "]"
              << std::endl;
}

// ─── Helper: collect N samples, save to CSV, return raw vectors ───────────────
void collectSamples(RTDEReceiveInterface& rx,
                    std::ofstream& csv,
                    const std::string& pose_name,
                    const std::string& phase,     // "pre_zero" or "post_zero"
                    int n_samples,
                    std::vector<double>& out_fz)  // for deadzone analysis
{
    // Reference time for this collection block
    auto t_start = std::chrono::steady_clock::now();
    out_fz.clear();

    std::cout << "  Collecting " << n_samples << " samples [" 
              << pose_name << " / " << phase << "] ..." << std::endl;

    for (int i = 0; i < n_samples; ++i) {
        auto t_now = std::chrono::steady_clock::now();
        double ts_ms = std::chrono::duration<double, std::milli>(t_now - t_start).count();

        std::vector<double> ft = rx.getActualTCPForce();
        // ft = [Fx, Fy, Fz, Tx, Ty, Tz]

        out_fz.push_back(ft[2]);

        // Write to CSV
        csv << std::fixed << std::setprecision(4)
            << ts_ms    << ","
            << pose_name << ","
            << phase    << ","
            << ft[0]    << ","
            << ft[1]    << ","
            << ft[2]    << ","
            << ft[3]    << ","
            << ft[4]    << ","
            << ft[5]    << "\n";

        // Print every 50 samples so terminal is not flooded
        if (i % 50 == 0) {
            std::cout << "    sample " << std::setw(3) << i
                      << "  Fx=" << std::setw(7) << ft[0]
                      << "  Fy=" << std::setw(7) << ft[1]
                      << "  Fz=" << std::setw(7) << ft[2]
                      << "  Tx=" << std::setw(7) << ft[3]
                      << "  Ty=" << std::setw(7) << ft[4]
                      << "  Tz=" << std::setw(7) << ft[5]
                      << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(SAMPLE_INTERVAL_MS));
    }
    std::cout << "  Done." << std::endl;
}

// ─── Main ─────────────────────────────────────────────────────────────────────
int main() {
    std::cout << "=== Experiment 0: Sensor Zeroing Protocol Validation ===" << std::endl;
    std::cout << "Output: " << OUTPUT_FILE << std::endl << std::endl;

    // ── Define 3 poses (joint angles in RADIANS) ─────────────────────────────
    // !! IMPORTANT: Verify these are safe for YOUR workspace before running !!
    // Format: [base, shoulder, elbow, wrist1, wrist2, wrist3]
    //
    // Pose A: Arm roughly upright (home-like)
    // Pose B: Shoulder tilted forward ~30°
    // Pose C: Shoulder tilted forward ~60°, elbow bent
    //
    // Convert from degrees: rad = deg * M_PI / 180.0
    const double DEG = M_PI / 180.0;

    struct Pose {
        std::string name;
        std::vector<double> joints;  // radians
    };

    std::vector<Pose> poses = {
        {"A", {0*DEG,  -90*DEG,   0*DEG,  -90*DEG,  0*DEG, 0*DEG}},
        {"B", {0*DEG,  -60*DEG,  60*DEG,  -90*DEG,  0*DEG, 0*DEG}},
        {"C", {0*DEG,  -45*DEG,  90*DEG,  -90*DEG,  0*DEG, 0*DEG}}
    };

    // ── Open CSV ─────────────────────────────────────────────────────────────
    std::ofstream csv(OUTPUT_FILE);
    if (!csv.is_open()) {
        std::cerr << "[ERROR] Cannot open output file: " << OUTPUT_FILE << std::endl;
        return 1;
    }
    csv << "timestamp_ms,pose,phase,Fx,Fy,Fz,Tx,Ty,Tz\n";

    try {
        RTDEReceiveInterface rtde_rx(ROBOT_IP);
        RTDEControlInterface rtde_tx(ROBOT_IP);

        // Summary table for all poses
        struct PoseSummary {
            std::string name;
            Stats pre_zero, post_zero;
        };
        std::vector<PoseSummary> summaries;

        // ── Loop over 3 poses ─────────────────────────────────────────────────
        for (const auto& pose : poses) {
            std::cout << "\n============================================================" << std::endl;
            std::cout << "POSE " << pose.name << std::endl;
            std::cout << "============================================================" << std::endl;

            // Move to pose
            std::cout << "[MOVE] Moving to Pose " << pose.name << " ..." << std::endl;
            rtde_tx.moveJ(pose.joints, 0.3, 0.3);  // speed=0.3 rad/s, accel=0.3 rad/s²
            std::this_thread::sleep_for(std::chrono::seconds(2));  // settle
            std::cout << "[MOVE] Arrived at Pose " << pose.name << std::endl;

            // ── Phase 1: Pre-zero measurement ─────────────────────────────────
            std::cout << "\n--- Phase: PRE-ZERO ---" << std::endl;
            std::vector<double> fz_pre;
            collectSamples(rtde_rx, csv, pose.name, "pre_zero", N_SAMPLES, fz_pre);
            Stats stats_pre = computeStats(fz_pre);
            std::cout << "  Fz statistics:" << std::endl;
            printStats("Fz pre-zero", stats_pre);

            // ── Zero the sensor ───────────────────────────────────────────────
            std::cout << "\n[ZERO] Calling zeroFtSensor()..." << std::endl;
            rtde_tx.zeroFtSensor();
            std::this_thread::sleep_for(std::chrono::seconds(3));
            std::cout << "[ZERO] Done. Waiting 3s for settle..." << std::endl;

            // ── Phase 2: Post-zero measurement ────────────────────────────────
            std::cout << "\n--- Phase: POST-ZERO ---" << std::endl;
            std::vector<double> fz_post;
            collectSamples(rtde_rx, csv, pose.name, "post_zero", N_SAMPLES, fz_post);
            Stats stats_post = computeStats(fz_post);
            std::cout << "  Fz statistics:" << std::endl;
            printStats("Fz post-zero", stats_post);

            summaries.push_back({pose.name, stats_pre, stats_post});
        }

        // ── Final summary table ───────────────────────────────────────────────
        csv.close();

        std::cout << "\n\n=========================================================" << std::endl;
        std::cout << "SUMMARY TABLE" << std::endl;
        std::cout << "=========================================================" << std::endl;
        std::cout << std::fixed << std::setprecision(4);
        std::cout << std::left
                  << std::setw(6)  << "Pose"
                  << std::setw(12) << "PreZ_mean"
                  << std::setw(12) << "PostZ_mean"
                  << std::setw(12) << "PostZ_std"
                  << std::setw(12) << "PostZ_p2p"
                  << std::setw(14) << "Deadzone_rec"
                  << std::endl;
        std::cout << "---------------------------------------------------------" << std::endl;

        for (const auto& s : summaries) {
            double deadzone_rec = std::max(2.0, s.post_zero.peak_to_peak * 2.0);
            std::cout << std::setw(6)  << s.name
                      << std::setw(12) << s.pre_zero.mean
                      << std::setw(12) << s.post_zero.mean
                      << std::setw(12) << s.post_zero.std_dev
                      << std::setw(12) << s.post_zero.peak_to_peak
                      << std::setw(14) << deadzone_rec
                      << " N" << std::endl;
        }

        std::cout << "\n[DONE] Data saved to: " << OUTPUT_FILE << std::endl;
        std::cout << "Run the Python script to generate plots." << std::endl;

    } catch (std::exception& e) {
        std::cerr << "[FAIL] " << e.what() << std::endl;
        csv.close();
        return 1;
    }

    return 0;
}