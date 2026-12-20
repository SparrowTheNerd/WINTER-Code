#pragma once
// Flight state machine: detects and logs flight phases. It does not fire pyros.

#include <stdint.h>
#include <Eigen/Dense>

enum FlightState : uint8_t {
    STATE_PAD = 0,
    STATE_BURN,
    STATE_COAST,
    STATE_BALLISTIC,
    STATE_DROGUE,
    STATE_MAIN,
    STATE_LANDED
};

// Tuning constants. Accelerations are specific force in G (reads +1G when upright on the pad)
namespace FlightConfig {
    // ascent
    constexpr double BURN_ACCEL_G = 2.0;        // body-axis accel at or above this -> motor burn
    constexpr double COAST_ACCEL_G = 0.0;       // body-axis accel below this -> coast (drag decelerating)
    constexpr double BURN_HOLD = 0.1;           // s the burn condition must hold
    constexpr double COAST_HOLD = 0.1;          // s the coast condition must hold
    constexpr double FALSE_LAUNCH_TIME = 3.0;   // s after the first burn trigger to check for altitude gain
    constexpr double FALSE_LAUNCH_ALT = 10.0;   // m of baro altitude gain required by then, otherwise back to pad

    // apogee
    constexpr double MACH_LOCKOUT = 30.0;       // s after launch before apogee detection is armed
    constexpr double APOGEE_RATE = 0.0;         // climb rate (m/s) below this counts as descending
    constexpr double APOGEE_HOLD = 5.0;         // s the climb rate must stay below APOGEE_RATE
    constexpr double APOGEE_MIN_ALT = 30.0;     // m above pad that must be reached before apogee can be detected

    // descent (accel uses the low-passed total magnitude)
    constexpr double ACCEL_LPF_TAU = 0.5;       // s, time constant of the accel magnitude low-pass
    constexpr double ZERO_G_MAX = 0.3;          // magnitude below this is "close to 0G"
    constexpr double ONE_G_TOL = 0.3;           // |magnitude - 1| below this is "close to 1G"
    constexpr double DROGUE_RATE_MIN = 50.0;    // m/s descent
    constexpr double DROGUE_RATE_MAX = 100.0;   // m/s descent; faster than this is ballistic
    constexpr double MAIN_RATE_MIN = 2.0;       // m/s descent
    constexpr double MAIN_RATE_MAX = 10.0;      // m/s descent
    constexpr double DESCENT_HOLD = 1.0;        // s a descent condition must hold before switching state

    // landing
    constexpr double LANDED_ALT_MARGIN = 1.0;   // m; a new low must be this far below the previous one to count as still descending
    constexpr double LANDED_HOLD = 5.0;         // s without a new altitude low -> landed

    // altitude and rate estimation
    constexpr double BARO_WINDOW = 1.0;         // s of baro samples in the climb-rate regression
    constexpr int    BARO_MIN_SAMPLES = 5;      // minimum samples for a valid regression
    constexpr double GPS_TIMEOUT = 0.5;         // s; GPS data older than this is not used
    constexpr double GPS_MAX_SPEED_ACC = 1.5;   // m/s; GPS velocity only used when u-blox sAcc is at or below this

    // logging
    constexpr double DESCENT_LOG_INTERVAL = 1.0; // s between log writes after apogee
}

struct FlightInputs {
    double t;                 // s since the main loop started
    Eigen::Vector3d accel;    // body-frame specific force from the in-range accelerometer (m/s^2)
    bool baroNew;             // a new baro conversion completed this cycle
    double baroAlt;           // m, pressure altitude
    bool gpsNew;              // a new NAV-PVT packet arrived this cycle
    bool gpsFixOK;            // u-blox gnssFixOK flag
    double gpsAlt;            // m, height above MSL
    double gpsClimbRate;      // m/s, positive up (-velD)
    double gpsSpeedAcc;       // m/s, u-blox speed accuracy estimate
};

class FlightStateMachine {
    public:
        void init(double padBaroAlt, double padGpsAlt, bool padGpsValid);
        void update(const FlightInputs& in);

        bool ekfEnabled() const { return !apogeeDetected; }  // the EKF is not run after apogee
        double logInterval() const { return apogeeDetected ? FlightConfig::DESCENT_LOG_INTERVAL : 0.0; }

        FlightState state = STATE_PAD;
        bool apogeeDetected = false;
        bool gpsUsed = false;      // climbRate and altAGL came from GPS this cycle (otherwise baro)
        double climbRate = 0.0;    // m/s, positive up
        double altAGL = 0.0;       // m above the pad
        double maxAltAGL = 0.0;    // m
        double accelMagG = 1.0;    // low-passed total accel magnitude (G)
        double launchTime = -1.0;  // s, start of the first burn
        double apogeeTime = -1.0;  // s, when the climb rate first went negative before apogee was confirmed
        double landedTime = -1.0;  // s

    private:
        // Tracks how long a condition has been continuously true
        struct Hold {
            double start = -1.0;
            bool update(bool cond, double t, double duration) {
                if (!cond) { start = -1.0; return false; }
                if (start < 0.0) { start = t; }
                return (t - start) >= duration;
            }
            void reset() { start = -1.0; }
        };

        void enter(FlightState next);
        void pushBaro(double t, double altAGL);

        Hold burnHold, coastHold, apogeeHold;
        Hold ballisticHold, drogueHold, mainHold;

        bool hasCoasted = false;     // a coast has been seen, so later burns are stages lighting
        double padBaroAlt = 0.0;
        double padGpsAlt = 0.0;
        bool padGpsValid = false;
        double lastT = -1.0;

        // baro altitude ring buffer for a least-squares climb rate
        static constexpr int BARO_BUF = 64;
        double baroT[BARO_BUF];
        double baroH[BARO_BUF];
        int baroHead = 0;
        int baroCount = 0;
        double baroRate = 0.0;       // m/s
        double baroAltAGL = 0.0;     // m, regression-smoothed altitude at the latest sample

        // latest GPS data
        double gpsTime = -1.0;
        bool gpsGood = false;
        double gpsRate = 0.0;
        double gpsAltAGL = 0.0;

        // landing detection
        double lowestAlt = 0.0;
        double lowestAltTime = 0.0;
};
