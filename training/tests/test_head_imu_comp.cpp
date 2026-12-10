// Build with c++ -std=c++17 -Imain/boards/hover from the repository root.
#include "head_imu_comp.h"
#include "rl_controller.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

using namespace hover_rl;

static constexpr float kDegToRad = 0.0174532925f;

// Synthesize imu.cc head-frame accelerometer and gyro readings for a robot with:
//   body pitch P_deg, body roll R_deg, head pan q_deg, head pan rate w_head_dps,
//   and IMU mounting tilt (pm_deg, rm_deg) inside the head.
static void synth_imu(float P_deg, float R_deg, float q_deg, float w_head_dps,
                      float pm_deg, float rm_deg,
                      float& ax, float& ay, float& az,
                      float& gx, float& gy, float& gz) {
    // Specific force in body frame (x=fwd, y=left, z=up) for pitch P (about +y) and roll R (about +x):
    //   R_wb = Ry(P) * Rx(R), world up = (0, 0, g), f_body = R_wb^T * (0, 0, g)
    const float P = P_deg * kDegToRad;
    const float R = R_deg * kDegToRad;
    const float g = 9.81f;
    // Ry(P)^T * (0, 0, g) = (-g*sin(P), 0, g*cos(P))
    // Rx(R)^T * (-g*sin(P), 0, g*cos(P)) = (-g*sin(P), g*sin(R)*cos(P), g*cos(R)*cos(P))
    // Note: in imu.cc convention roll > 0 means az > 0 => f_body_y = -g*sin(R)*cos(P)
    const float fb_x = -g * sinf(P);
    const float fb_y = -g * sinf(R) * cosf(P);
    const float fb_z = g * cosf(R) * cosf(P);

    // Body -> leveled head frame: Rz(-q)
    const float q = q_deg * kDegToRad;
    const float cq = cosf(q), sq = sinf(q);
    const float fh_x = cq * fb_x + sq * fb_y;
    const float fh_y = -sq * fb_x + cq * fb_y;
    const float fh_z = fb_z;

    // Leveled head -> tilted IMU frame: R_hi^T = Rx(+rm) * Ry(-pm)
    const float pm = pm_deg * kDegToRad;
    const float rm = rm_deg * kDegToRad;
    const float cp = cosf(pm), sp = sinf(pm);
    const float cr = cosf(rm), sr = sinf(rm);
    auto tilt = [&](float vx, float vy, float vz, float& ox, float& oy, float& oz) {
        const float x1 = cp * vx - sp * vz;
        const float y1 = vy;
        const float z1 = sp * vx + cp * vz;
        ox = x1;
        oy = cr * y1 - sr * z1;
        oz = sr * y1 + cr * z1;
    };

    float fi_x, fi_y, fi_z;
    tilt(fh_x, fh_y, fh_z, fi_x, fi_y, fi_z);
    ax = fi_z;
    ay = -fi_x;
    az = -fi_y;

    float wi_x, wi_y, wi_z;
    tilt(0.0f, 0.0f, w_head_dps, wi_x, wi_y, wi_z);
    gx = wi_x;
    gy = -wi_z;
    gz = -wi_y;
}

int main() {
    // 1. Exact 3D invariance across q_head in [-75, +75] deg and w_head = +-150 dps.
    const float pm = 5.0f, rm = -4.3f;
    for (float q : {-75.0f, -55.0f, -30.0f, 0.0f, 35.0f, 60.0f, 75.0f}) {
        float ax, ay, az, gx, gy, gz;
        synth_imu(0.0f, 0.0f, q, 150.0f, pm, rm, ax, ay, az, gx, gy, gz);
        const auto p0 = ProjectHeadImu(ax, ay, az, gx, gy, gz, q, pm, rm);
        assert(fabsf(p0.pitch_acc_deg - pm) < 1e-3f);
        assert(fabsf(p0.roll_acc_deg) < 1e-3f);
        assert(fabsf(p0.pitch_gyro_dps) < 1e-3f);

        // Non-zero body pitch (+12 deg) with zero roll: pitch and roll remain exact and orthogonal.
        synth_imu(12.0f, 0.0f, q, -150.0f, pm, rm, ax, ay, az, gx, gy, gz);
        const auto p1 = ProjectHeadImu(ax, ay, az, gx, gy, gz, q, pm, rm);
        assert(fabsf(p1.pitch_acc_deg - (12.0f + pm)) < 2e-2f);
        assert(fabsf(p1.roll_acc_deg) < 2e-2f);
        assert(fabsf(p1.pitch_gyro_dps) < 1e-3f);

        // Non-zero body roll (+8 deg) with zero pitch: does not leak into pitch.
        synth_imu(0.0f, 8.0f, q, 0.0f, pm, rm, ax, ay, az, gx, gy, gz);
        const auto p2 = ProjectHeadImu(ax, ay, az, gx, gy, gz, q, pm, rm);
        assert(fabsf(p2.pitch_acc_deg - pm) < 2e-2f);
        assert(fabsf(p2.roll_acc_deg - 8.0f) < 2e-2f);
    }

    // 2. Zero pitch shift at q_head == 0 regardless of mount_pitch_deg (no feedback loop while learning).
    {
        float ax, ay, az, gx, gy, gz;
        synth_imu(2.5f, 0.0f, 0.0f, 0.0f, 5.2f, -4.3f, ax, ay, az, gx, gy, gz);
        const float p_at_4 = ProjectHeadImu(ax, ay, az, gx, gy, gz, 0.0f, 4.0f, 0.0f).pitch_acc_deg;
        const float p_at_5 = ProjectHeadImu(ax, ay, az, gx, gy, gz, 0.0f, 5.2f, -4.3f).pitch_acc_deg;
        const float p_at_m2 = ProjectHeadImu(ax, ay, az, gx, gy, gz, 0.0f, -2.0f, 3.0f).pitch_acc_deg;
        assert(fabsf(p_at_4 - p_at_5) < 5e-2f);
        assert(fabsf(p_at_4 - p_at_m2) < 1e-1f);
    }

    // 3. Exact recovery of (pm, rm) from raw quiet accelerometer at any q_head (even -7 deg servo deadzone).
    {
        float ax, ay, az, gx, gy, gz;
        synth_imu(0.0f, 0.0f, -7.2f, 0.0f, -2.3f, 5.1f, ax, ay, az, gx, gy, gz);
        float p_out = 0.0f, r_out = 0.0f;
        assert(HeadMountFromRawAccel(ax, ay, az, &p_out, &r_out));
        assert(fabsf(p_out - (-2.3f)) < 1e-3f);
        assert(fabsf(r_out - 5.1f) < 1e-3f);
    }

    // 4. Online estimator gating, convergence, clamping, and preservation across resetQuiet().
    {
        HeadMountEstimator est;
        assert(est.pitchDeg() == kDefaultHeadMountPitchDeg);
        assert(est.rollDeg() == kDefaultHeadMountRollDeg);

        float ax, ay, az, gx, gy, gz;
        synth_imu(0.0f, 0.0f, -7.0f, 0.0f, 5.0f, -4.3f, ax, ay, az, gx, gy, gz);

        // Must not update before kMinQuietS (0.4 s) or when not quiet.
        for (int i = 0; i < 50; ++i) assert(!est.update(0.0065f, true, ax, ay, az));
        assert(est.pitchDeg() == kDefaultHeadMountPitchDeg);
        assert(!est.update(0.0065f, false, ax, ay, az));  // resets quiet streak
        for (int i = 0; i < 50; ++i) assert(!est.update(0.0065f, true, ax, ay, az));

        // Sustained quiet stand converges rapidly (<0.2 deg in ~2.6 s) and tightly after settling.
        for (int i = 0; i < 400; ++i) est.update(0.0065f, true, ax, ay, az);
        assert(fabsf(est.pitchDeg() - 5.0f) < 0.1f);
        assert(fabsf(est.rollDeg() - (-4.3f)) < 0.2f);
        for (int i = 0; i < 600; ++i) est.update(0.0065f, true, ax, ay, az);
        assert(fabsf(est.pitchDeg() - 5.0f) < 0.03f);
        assert(fabsf(est.rollDeg() - (-4.3f)) < 0.05f);

        // Rejects shock / upside-down samples and preserves learned angles across resetQuiet().
        assert(!est.update(0.0065f, true, -9.8f, 0.0f, 0.0f));
        assert(!est.update(0.0065f, true, 15.0f, 0.0f, 0.0f));
        const float saved_p = est.pitchDeg(), saved_r = est.rollDeg();
        est.resetQuiet();
        assert(est.pitchDeg() == saved_p && est.rollDeg() == saved_r);
    }

    // 5. Real rev20 quasi-static accelerometer checkpoints (from sim/docs/data/gesture_run_rev20_full_2026-11-16.json).
    {
        // Learned from 1.5 s quiet stand at qh = -7.2 deg: (pm, rm) = (+4.88, -3.70) deg.
        const float pm_real = 4.88f, rm_real = -3.70f;
        const auto p_neg55 = ProjectHeadImu(9.77f, 0.88f, -0.66f, 0, 0, 0, -54.8f, pm_real, rm_real);
        const auto p_zero = ProjectHeadImu(9.78f, 0.89f, -0.63f, 0, 0, 0, -7.1f, pm_real, rm_real);
        const auto p_pos35 = ProjectHeadImu(9.75f, 0.70f, -0.72f, 0, 0, 0, 34.0f, pm_real, rm_real);
        // Pitch stays tightly clustered around pm_real across a 90 deg head sweep; roll stays near 0.
        assert(fabsf(p_neg55.pitch_acc_deg - p_zero.pitch_acc_deg) < 0.6f);
        assert(fabsf(p_pos35.pitch_acc_deg - p_zero.pitch_acc_deg) < 1.2f);
        assert(fabsf(p_neg55.roll_acc_deg) < 1.0f);
        assert(fabsf(p_zero.roll_acc_deg) < 1.0f);
        assert(fabsf(p_pos35.roll_acc_deg) < 1.0f);
    }

    // 6. RlController applies imu_zero_deg (and gesture bias) directly without cos(q_head) attenuation.
    {
        RlController c1, c2;
        Signals s1{}, s2{};
        s1.imu_ok = s2.imu_ok = true;
        s1.imu_zero_deg = s2.imu_zero_deg = 4.0f;
        s1.pitch_deg = s2.pitch_deg = 4.0f;
        s1.q_head_deg = 0.0f;
        s2.q_head_deg = 60.0f;
        s2.yaw_deg = 60.0f;  // keep base_yaw = yaw - q_head == 0
        for (int ms = 5; ms <= 300; ms += 5) {
            s1.now_us = s1.wheel1_us = s1.wheel2_us = ms * 1000;
            s2.now_us = s2.wheel1_us = s2.wheel2_us = ms * 1000;
            const auto o1 = c1.step(s1);
            const auto o2 = c2.step(s2);
            assert(fabsf(o1.pitch_rad - o2.pitch_rad) < 1e-6f);
            assert(fabsf(o1.tor1 - o2.tor1) < 1e-4f);
            assert(fabsf(o1.tor2 - o2.tor2) < 1e-4f);
        }
    }

    // 7. RlController isolates head-spin yaw rate from policy obs/er_int while preserving body-spin response.
    {
        RlController c_head, c_body;
        Signals sh{}, sb{};
        sh.imu_ok = sb.imu_ok = true;
        sh.imu_zero_deg = sb.imu_zero_deg = 4.0f;
        sh.pitch_deg = sb.pitch_deg = 4.0f;
        // First settle 300 ms to finish ramp.
        for (int ms = 5; ms <= 300; ms += 5) {
            sh.now_us = sh.wheel1_us = sh.wheel2_us = ms * 1000;
            sb.now_us = sb.wheel1_us = sb.wheel2_us = ms * 1000;
            c_head.step(sh);
            c_body.step(sb);
        }
        // Fast +200 dps head spin with wheels stationary vs actual body spin:
        sh.head_moving = true;
        sh.yaw_rate_dps = 200.0f;
        sb.head_moving = false;
        sb.yaw_rate_dps = 200.0f;
        hover_rl::Output oh{}, ob{};
        for (int ms = 305; ms <= 560; ms += 5) {
            sh.now_us = sh.wheel1_us = sh.wheel2_us = ms * 1000;
            sb.now_us = sb.wheel1_us = sb.wheel2_us = ms * 1000;
            oh = c_head.step(sh);
            ob = c_body.step(sb);
        }
        const float cd_head = 0.5f * (oh.right - oh.left);
        const float cd_body = 0.5f * (ob.right - ob.left);
        assert(fabsf(c_head.policy().yawErrorIntegral()) < 0.05f);
        assert(fabsf(cd_head) < 5.0f);
        assert(fabsf(c_body.policy().yawErrorIntegral()) > 0.5f);
        assert(cd_body < -25.0f);

        // After head stops (even 6 deg short of target) and 0.4 s hold expires, raw gyro resumes cleanly.
        sh.head_moving = false;
        sh.yaw_rate_dps = 0.0f;
        for (int ms = 565; ms <= 1000; ms += 5) {
            sh.now_us = sh.wheel1_us = sh.wheel2_us = ms * 1000;
            c_head.step(sh);
        }
        sh.yaw_rate_dps = 120.0f;
        for (int ms = 1005; ms <= 1250; ms += 5) {
            sh.now_us = sh.wheel1_us = sh.wheel2_us = ms * 1000;
            oh = c_head.step(sh);
        }
        assert(fabsf(c_head.policy().yawErrorIntegral()) > 0.3f);
    }

    // 8. Online GyroBiasEstimator recovers true roll/pitch bias from corrupted boot calibration.
    {
        GyroBiasEstimator gbe;
        gbe.seed(0.0f, -3.25f);
        // Must not adapt during the initial 0.6 s deadtime.
        for (int i = 0; i < 80; ++i) assert(!gbe.update(0.0065f, true, 4.68f, -0.40f));
        assert(fabsf(gbe.bx() - 0.0f) < 1e-5f);
        // Quiet standing for ~4.2 s converges rapidly (e^(-2.5)*e^(-0.14) ~ 7% residual), and tightly after settling.
        for (int i = 0; i < 650; ++i) gbe.update(0.0065f, true, 4.68f, -0.40f);
        assert(fabsf(gbe.bx() - 4.68f) < 0.40f);
        assert(fabsf(gbe.bz() - (-0.40f)) < 0.25f);
        for (int i = 0; i < 1800; ++i) gbe.update(0.0065f, true, 4.68f, -0.40f);
        assert(fabsf(gbe.bx() - 4.68f) < 0.10f);
        assert(fabsf(gbe.bz() - (-0.40f)) < 0.08f);
        // Rejects fast motion spikes without corrupting learned bias.
        const float saved_x = gbe.bx();
        assert(!gbe.update(0.0065f, true, 50.0f, 0.0f));
        assert(gbe.bx() == saved_x);
    }

    // 7) Time-constant wheel velocity EMA: polling rate invariance (19 ms vs 39 ms) & single-count ripple suppression.
    {
        auto run_wheel_step = [](int64_t poll_us, float speed_m_s, float tau_s) {
            hover_rl::RlController rl;
            rl.cfg.wheel_tau_s = tau_s;
            rl.reset();
            int64_t now = 1000000;
            int64_t last_w = now;
            float cnt = 0.0f;
            hover_rl::Output last_out;
            // Seed + step for 0.14 s (~2 * tau)
            for (int k = 0; k < 25; ++k) {
                hover_rl::Signals s;
                s.now_us = now;
                s.imu_ok = true;
                if (now - last_w >= poll_us) {
                    const float dt_w = (float)(now - last_w) * 1e-6f;
                    cnt += (speed_m_s * dt_w) / hover_rl::RlController::kMetersPerCount;
                    last_w = now;
                }
                s.wheel1_counts = s.wheel2_counts = cnt;
                s.wheel1_us = s.wheel2_us = last_w;
                last_out = rl.step(s);
                now += 6500;
            }
            return last_out.v_wheel;
        };
        const float v_19ms = run_wheel_step(19500, 0.10f, 0.070f);
        const float v_39ms = run_wheel_step(39000, 0.10f, 0.070f);
        assert(v_19ms > 0.065f && v_19ms < 0.098f);
        assert(v_39ms > 0.065f && v_39ms < 0.098f);
        assert(fabsf(v_19ms - v_39ms) < 0.012f);  // consistent time-constant across 2x polling rate change
    }

    // 8) Spectral-ratio chatter guard: ignores 1 Hz stick-slip, catches sustained 12 Hz chatter, freezes on large tilt.
    {
        hover_rl::RlController rl;
        rl.reset();
        int64_t now = 1000000;
        const float dt = 0.0065f;
        // 8a) Low-frequency 1.0 Hz stick-slip oscillation (±4 deg pitch, ±25 dps dq) for 2.5 s -> att must stay 0.
        for (int k = 0; k < 400; ++k) {
            const float t = k * dt;
            hover_rl::Signals s;
            s.now_us = now;
            s.imu_ok = true;
            s.pitch_deg = 4.0f * sinf(2.0f * 3.1415926f * 1.0f * t);
            s.dq_dps = 25.13f * cosf(2.0f * 3.1415926f * 1.0f * t);
            s.wheel1_us = s.wheel2_us = now;
            rl.step(s);
            now += 6500;
        }
        assert(rl.chatterAttenuation() == 0.0f);

        // 8b) High-frequency 12 Hz chatter (±0.6 deg pitch, ±45 dps dq) for 2.0 s -> att must ramp up cleanly.
        for (int k = 0; k < 310; ++k) {
            const float t = k * dt;
            hover_rl::Signals s;
            s.now_us = now;
            s.imu_ok = true;
            s.pitch_deg = 0.6f * sinf(2.0f * 3.1415926f * 12.0f * t);
            s.dq_dps = 45.2f * cosf(2.0f * 3.1415926f * 12.0f * t);
            s.wheel1_us = s.wheel2_us = now;
            rl.step(s);
            now += 6500;
        }
        const float att_chatter = rl.chatterAttenuation();
        assert(att_chatter > 0.35f);

        // 8c) Big push tilt (18 deg) -> att must stay frozen (neither ramp up nor drop to 0).
        for (int k = 0; k < 40; ++k) {
            hover_rl::Signals s;
            s.now_us = now;
            s.imu_ok = true;
            s.pitch_deg = 18.0f;
            s.dq_dps = 0.0f;
            s.wheel1_us = s.wheel2_us = now;
            rl.step(s);
            now += 6500;
        }
        assert(fabsf(rl.chatterAttenuation() - att_chatter) < 1e-5f);

        // 8d) reset() clears chatter attenuation cleanly.
        rl.reset();
        assert(rl.chatterAttenuation() == 0.0f);
    }

    // 9) PitchZeroTrimEstimator: deadband immunity, hold gate, sign consistency, clamp, and pickup preservation.
    {
        hover_rl::PitchZeroTrimEstimator pzt;
        assert(pzt.trimDeg() == 0.0f);
        // 9a) Normal unit (|ev_int| <= 0.07): never adapts.
        for (int k = 0; k < 500; ++k) {
            assert(!pzt.update(0.0065f, true, 0.05f, -3.0f));
        }
        assert(pzt.trimDeg() == 0.0f);
        // 9b) Brief spike (< 0.45 s hold time) never adapts.
        for (int k = 0; k < 50; ++k) {
            assert(!pzt.update(0.0065f, true, 0.25f, -8.5f));
        }
        assert(pzt.trimDeg() == 0.0f);
        // 9c) Sign inconsistency (ev > 0 with pitch_rel > 0) is rejected.
        for (int k = 0; k < 200; ++k) {
            assert(!pzt.update(0.0065f, true, 0.25f, +3.0f));
        }
        assert(pzt.trimDeg() == 0.0f);
        // 9d) Persistent negative-offset saturation (ev=+0.25, pitch_rel=-8.5) moves trim negatively.
        int moved = 0;
        for (int k = 0; k < 400; ++k) {
            if (pzt.update(0.0065f, true, 0.25f, -8.5f - pzt.trimDeg())) ++moved;
        }
        assert(moved > 100);
        assert(pzt.trimDeg() < -3.0f && pzt.trimDeg() >= -hover_rl::PitchZeroTrimEstimator::kMaxTrimDeg);
        // 9e) resetHold() preserves learned trim across pickups, reset() clears it.
        const float learned = pzt.trimDeg();
        pzt.resetHold();
        assert(pzt.trimDeg() == learned);
        // 9f) Clamps cleanly at ±kMaxTrimDeg on extreme sustained bias.
        for (int k = 0; k < 2000; ++k) {
            pzt.update(0.0065f, true, 0.25f, -18.0f);
        }
        assert(fabsf(pzt.trimDeg() - (-hover_rl::PitchZeroTrimEstimator::kMaxTrimDeg)) < 1e-4f);
        pzt.reset();
        assert(pzt.trimDeg() == 0.0f);
        for (int k = 0; k < 2000; ++k) {
            pzt.update(0.0065f, true, -0.25f, +18.0f);
        }
        assert(fabsf(pzt.trimDeg() - hover_rl::PitchZeroTrimEstimator::kMaxTrimDeg) < 1e-4f);
    }

    // 10) MoveTrimGate: state-based move lifecycle, overshoot settle, & wall-pinned windup protection.
    {
        hover_rl::MoveTrimGate gate;
        hover_rl::PitchZeroTrimEstimator pzt;
        constexpr float dt = 0.0065f;
        assert(!gate.active() && !gate.windupHeld() && !gate.paused());

        // 10a) Blocked forward move lasting 20 s (far beyond the old 6 s timeout) at lead=3.5 cm
        //      (below stall_v_cmd so stall guard does not fire): trim must stay strictly 0.00 deg.
        gate.start();
        assert(gate.active());
        for (int k = 0; k < 3100; ++k) {  // ~20.15 s at 6.5 ms
            const bool paused = gate.update(dt, true, false, false, +0.035f, +0.045f, 0.0f, 0.165f, -0.25f);
            assert(paused);
            pzt.update(dt, !paused, -0.25f, +5.0f);
        }
        assert(gate.active());
        assert(pzt.trimDeg() == 0.0f);

        // 10b) Overshoot-and-blocked & mid-move target-change replay:
        //      (1) robot passes through ±5 mm while wheels are still moving (+0.05 m/s), coasts 3 cm past
        //          target (lead=-0.030 m), and is blocked trying to reverse (v_cmd=-0.0375) for 20 s.
        //      (2) mid-move target change landing right on wheel_x (e.g. +5 cm then at 3 cm add -2 cm -> lead=0)
        //          while wheels are still moving MUST keep gate active until settled, not clear immediately.
        gate.start();  // mid-move target lands at lead=0 while wheels still moving
        for (int k = 0; k < 15; ++k) {  // ~0.10 s crossing ±5 mm while still moving
            assert(gate.update(dt, true, false, false, 0.0f - 0.0006f * k, +0.002f, +0.05f, 0.030f + 0.0006f * k, 0.01f));
        }
        assert(gate.active());
        for (int k = 0; k < 3100; ++k) {  // 20 s blocked 3 cm past target trying to reverse
            const bool paused = gate.update(dt, true, false, false, -0.030f, -0.0375f, 0.0f, 0.060f, +0.25f);
            assert(paused);
            pzt.update(dt, !paused, +0.25f, -4.5f);
        }
        assert(gate.active());
        assert(pzt.trimDeg() == 0.0f);

        // 10c) Huge dt spike (0.5 s) inside tolerance cannot complete arrival in one tick;
        //      normal settling inside ±5 mm with low wheel speed for >= 0.25 s clears active()
        //      and latches any residual windup until ev_int unwinds.
        assert(gate.update(0.5f, true, false, false, +0.002f, 0.0f, 0.0f, 0.198f, -0.24f));
        assert(gate.active());
        for (int k = 0; k < 35; ++k) {  // 0.2275 s < 0.25 s -> still active
            assert(gate.update(dt, true, false, false, +0.003f, +0.001f, +0.01f, 0.197f, -0.24f));
        }
        assert(gate.active());
        for (int k = 0; k < 5; ++k) {   // crosses 0.25 s hold -> completes and latches residual windup
            assert(gate.update(dt, true, false, false, +0.002f, 0.0f, 0.0f, 0.198f, -0.24f));
        }
        assert(!gate.active());
        assert(gate.windupHeld());
        assert(!gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.200f, -0.05f));
        assert(!gate.windupHeld());
        assert(pzt.trimDeg() == 0.0f);

        // 10d) Blocked backward move lasting 20 s at lead=-2.5 cm: trim stays 0.00 deg.
        gate.start();
        for (int k = 0; k < 3100; ++k) {
            const bool paused = gate.update(dt, true, false, false, -0.025f, -0.030f, 0.0f, 0.025f, +0.25f);
            assert(paused);
            pzt.update(dt, !paused, +0.25f, -5.0f);
        }
        assert(gate.active());
        assert(pzt.trimDeg() == 0.0f);

        // 10e) RobotStopMotion() while still moving (coasts past stable_pos and gets blocked)
        //      and while pinned against obstacle with ev_int=+0.25: trim stays 0.00 deg.
        gate.stop(0.025f, 0.01f);
        assert(gate.active());  // does not clear before wheels settle
        for (int k = 0; k < 500; ++k) {
            const bool paused = gate.update(dt, true, false, false, -0.030f, -0.0375f, 0.0f, 0.055f, +0.25f);
            assert(paused);
            pzt.update(dt, !paused, +0.25f, -4.5f);
        }
        assert(pzt.trimDeg() == 0.0f);
        gate.stop(0.025f, +0.25f);
        assert(gate.windupHeld());
        for (int k = 0; k < 1000; ++k) {
            const bool paused = gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.025f, +0.25f);
            assert(paused);
            pzt.update(dt, !paused, +0.25f, -5.0f);
        }
        assert(!gate.active() && gate.windupHeld());
        assert(pzt.trimDeg() == 0.0f);
        assert(!gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.025f, +0.04f));
        assert(!gate.paused());

        // 10f) Explicit stop() while ev_int is still small (0.01), followed by 2 s cancelled coasting
        //      (8.7 cm) during which ev_int grows to +0.11, then stops with 4 deg lean for 18 s (GPT P2):
        //      stop_settling_ re-checks wheel speed and ev_int after cancelled ends -> trim stays 0.00 deg!
        gate.start();
        gate.stop(0.05f, +0.01f);
        for (int k = 0; k < 310; ++k) {  // ~2.0 s stall_settle_s while coasting 8.7 cm
            const float x_coast = 0.05f + 0.087f * (float)k / 310.0f;
            const float ev_coast = 0.01f + 0.10f * (float)k / 310.0f;
            assert(gate.update(dt, true, true, false, 0.0f, 0.0f, +0.043f, x_coast, ev_coast));
        }
        for (int k = 0; k < 2800; ++k) {  // ~18 s stopped at x=0.137 with ev=+0.11, pitch_rel=-4 deg
            const bool paused = gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.137f, +0.11f);
            assert(paused);
            pzt.update(dt, !paused, +0.11f, -4.0f);
        }
        assert(!gate.active() && gate.windupHeld());
        assert(pzt.trimDeg() == 0.0f);
        assert(!gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.137f, +0.03f));
        assert(!gate.paused());

        // 10g) Joystick release scenarios (GPT P2):
        //      (1) Joystick released while wheels are still moving (+0.06 m/s), coasts 3 cm past stable_pos
        //          and gets blocked trying to reverse (v_cmd=-0.0375) for 20 s -> trim stays 0.00 deg!
        assert(gate.update(dt, true, false, true, 0.0f, +0.004f, +0.06f, 0.05f, +0.01f));
        for (int k = 0; k < 15; ++k) {
            assert(gate.update(dt, true, false, false, -0.002f * k, -0.002f, +0.06f, 0.05f + 0.002f * k, +0.02f));
        }
        assert(gate.active());
        for (int k = 0; k < 3100; ++k) {
            const bool paused = gate.update(dt, true, false, false, -0.030f, -0.0375f, 0.0f, 0.080f, +0.25f);
            assert(paused);
            pzt.update(dt, !paused, +0.25f, -4.5f);
        }
        assert(pzt.trimDeg() == 0.0f);
        //      (2) Joystick push into wall (reanchor=true, ev_int=-0.25), released while still pinned:
        //          settles 0.25 s then windup guard keeps trim at 0.00 deg for 20 s until ev_int unwinds.
        assert(gate.update(dt, true, false, true, 0.0f, +0.12f, 0.0f, 0.05f, -0.25f));
        for (int k = 0; k < 3100; ++k) {
            const bool paused = gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.05f, -0.25f);
            assert(paused);
            pzt.update(dt, !paused, -0.25f, +7.0f);
        }
        assert(!gate.active() && gate.windupHeld());
        assert(pzt.trimDeg() == 0.0f);
        assert(!gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.05f, -0.02f));

        // 10h) Free-drift unlock after windup latch: robot drifting >= 8 cm in ev_int direction
        //      unlocks trim cleanly (proves uncalibrated unit on open floor is not pinned).
        gate.start();
        for (int k = 0; k < 45; ++k) {  // settle at x=0.21 with ev_int=+0.25 -> latches windup
            assert(gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.21f, +0.25f));
        }
        assert(!gate.active() && gate.windupHeld());
        assert(!gate.update(dt, true, false, false, -0.10f, -0.07f, +0.08f, 0.30f, +0.25f));
        for (int k = 0; k < 300; ++k) {
            const bool paused = gate.update(dt, true, false, false, -0.12f, -0.07f, +0.08f, 0.32f, +0.25f);
            assert(!paused);
            pzt.update(dt, !paused, +0.25f, -8.5f - pzt.trimDeg());
        }
        assert(pzt.trimDeg() < -2.0f);

        // 10i) Stall cancel clears active() and pauses while cancelled; !balancing resets all state.
        gate.start();
        assert(gate.update(dt, true, true, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
        assert(!gate.active());
        assert(!gate.update(dt, true, false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
        gate.start();
        assert(!gate.update(dt, false, false, false, +0.20f, +0.07f, +0.05f, 0.0f, -0.25f));
        assert(!gate.paused());
    }

    // 11) RlController::clearSettle(): short 1-2 cm move after stop is not dropped by stall_settle_s,
    //     while natural wheel rebounds without a new move remain anchored and active stall blocks persist.
    {
        hover_rl::RlController rl;
        int64_t now = 1000000;
        auto make_sig = [&](int64_t us, float x, float sp, float pitch_deg) {
            hover_rl::Signals s;
            s.now_us = us;
            s.imu_ok = true;
            s.pitch_deg = pitch_deg;
            s.imu_zero_deg = 4.0f;
            s.wheel1_counts = s.wheel2_counts = x / hover_rl::RlController::kMetersPerCount;
            s.wheel1_us = s.wheel2_us = us;
            s.wheel_x_m = x;
            s.stable_pos_m = sp;
            return s;
        };
        // Warm up past stall_arm_s = 3.0 s.
        for (int k = 0; k < 520; ++k) {
            rl.step(make_sig(now, 0.0f, 0.0f, 4.0f));
            now += 6500;
        }
        // 11a) Stop -> 65 ms later while tilted (not calm) -> natural 1.5 cm rebound stays cancelled.
        rl.clearBlock();
        for (int k = 0; k < 10; ++k) {  // 65 ms
            const auto o = rl.step(make_sig(now, 0.0f, 0.015f, 8.5f));
            assert(o.run && o.cancel_move);
            now += 6500;
        }
        // 11b) Explicit new +2 cm move arrives 65 ms after stop: clearSettle() preserves it!
        rl.clearSettle();
        {
            const auto o = rl.step(make_sig(now, 0.0f, 0.020f, 8.5f));
            assert(o.run && !o.cancel_move);
            assert(o.v_cmd > 0.0f);
            now += 6500;
        }
        // 11c) Stop + new +2 cm move in the SAME control tick: clearSettle() drains pending clearBlock
        //      without re-arming settle_until_us_.
        rl.clearBlock();
        rl.clearSettle();
        {
            const auto o = rl.step(make_sig(now, 0.0f, 0.020f, 8.5f));
            assert(o.run && !o.cancel_move);
            assert(o.v_cmd > 0.0f);
            now += 6500;
        }
        // 11d) Active wall stall block is NOT cleared by clearSettle() (only clearBlock() clears block_dir_).
        bool gave_up = false;
        for (int k = 0; k < 650; ++k) {  // > 3.5 s blocked at x=0 with sp=+0.20 m
            const auto o = rl.step(make_sig(now, 0.0f, 0.20f, 8.5f));
            if (o.gave_up) {
                gave_up = true;
                now += 6500;
                break;
            }
            now += 6500;
        }
        assert(gave_up);
        rl.clearSettle();
        {
            const auto o = rl.step(make_sig(now, 0.0f, 0.20f, 8.5f));
            assert(o.run && o.cancel_move);  // wall block in +x still active!
        }
    }

    std::printf("test_head_imu_comp: ALL PASSED\n");
    return 0;
}
