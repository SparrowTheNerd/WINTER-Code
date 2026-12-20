#include "FlightState.h"
#include "AxisMapping.h"
#include <math.h>

using namespace FlightConfig;

/**
 * @brief  Set the pad reference altitudes; call once just before the main loop
 * @param  padBaroAlt: baro pressure altitude on the pad (m)
 * @param  padGpsAlt: GPS height above MSL on the pad (m)
 * @param  padGpsValid: GPS had a valid fix when padGpsAlt was taken
 */
void FlightStateMachine::init(double padBaroAlt, double padGpsAlt, bool padGpsValid) {
    this->padBaroAlt = padBaroAlt;
    this->padGpsAlt = padGpsAlt;
    this->padGpsValid = padGpsValid;
    state = STATE_PAD;
}

/**
 * @brief  Run one step of the state machine; call every main loop cycle
 */
void FlightStateMachine::update(const FlightInputs& in) {
    const double t = in.t;
    const double dt = (lastT < 0.0) ? 0.0 : (t - lastT);
    lastT = t;

    // --- altitude and climb rate estimation ---
    if (in.baroNew) {
        pushBaro(t, in.baroAlt - padBaroAlt);
    }

    if (in.gpsNew) {
        gpsTime = t;
        gpsGood = in.gpsFixOK && (in.gpsSpeedAcc <= GPS_MAX_SPEED_ACC);
        if (in.gpsFixOK && !padGpsValid && state == STATE_PAD) { // no fix at startup: take the reference once we get one, on the pad only
            padGpsAlt = in.gpsAlt;
            padGpsValid = true;
        }
        gpsRate = in.gpsClimbRate;
        gpsAltAGL = in.gpsAlt - padGpsAlt;
    }

    gpsUsed = gpsGood && padGpsValid && ((t - gpsTime) <= GPS_TIMEOUT);
    climbRate = gpsUsed ? gpsRate : baroRate;
    altAGL = gpsUsed ? gpsAltAGL : baroAltAGL;
    if (altAGL > maxAltAGL) { maxAltAGL = altAGL; }

    // --- acceleration ---
    const double aAxisG = in.accel.z() / GRAVITY;            // along the rocket axis
    const double aMagG = in.accel.norm() / GRAVITY;
    const double alpha = dt / (ACCEL_LPF_TAU + dt);
    accelMagG += alpha * (aMagG - accelMagG);

    // --- ascent: pad -> burn <-> coast (coast -> burn allows for later stages lighting) ---
    switch (state) {
        case STATE_PAD:
            if (burnHold.update(aAxisG >= BURN_ACCEL_G, t, BURN_HOLD)) {
                launchTime = burnHold.start;
                enter(STATE_BURN);
            }
            break;
        case STATE_BURN:
            // false launch (e.g. the rocket was bumped on the pad): first burn with no altitude gain -> back to pad
            if (!hasCoasted && (t - launchTime) >= FALSE_LAUNCH_TIME && baroAltAGL < FALSE_LAUNCH_ALT) {
                launchTime = -1.0;
                maxAltAGL = 0.0;
                enter(STATE_PAD);
                break;
            }
            if (coastHold.update(aAxisG < COAST_ACCEL_G, t, COAST_HOLD)) {
                hasCoasted = true;
                enter(STATE_COAST);
            }
            break;
        case STATE_COAST:
            if (!apogeeDetected && burnHold.update(aAxisG >= BURN_ACCEL_G, t, BURN_HOLD)) {
                enter(STATE_BURN);
            }
            break;
        default:
            break;
    }

    // --- apogee: armed after the mach lockout, needs the climb rate negative for APOGEE_HOLD ---
    if (!apogeeDetected && (state == STATE_BURN || state == STATE_COAST)
            && (t - launchTime) >= MACH_LOCKOUT && maxAltAGL >= APOGEE_MIN_ALT) {
        if (apogeeHold.update(climbRate < APOGEE_RATE, t, APOGEE_HOLD)) {
            apogeeDetected = true;
            apogeeTime = apogeeHold.start;
            lowestAlt = baroAltAGL;
            lowestAltTime = t;
        }
    }

    if (!apogeeDetected || state == STATE_LANDED) {
        return;
    }

    // --- landing: no new altitude low (baro) for LANDED_HOLD ---
    if (baroAltAGL < lowestAlt - LANDED_ALT_MARGIN) {
        lowestAlt = baroAltAGL;
        lowestAltTime = t;
    }
    if ((t - lowestAltTime) >= LANDED_HOLD) {
        landedTime = t;
        enter(STATE_LANDED);
        return;
    }

    // --- descent mode; ballistic stays monitored under chutes in case of chute failure ---
    const double descentRate = -climbRate;
    const bool nearZeroG = accelMagG < ZERO_G_MAX;
    const bool nearOneG = fabs(accelMagG - 1.0) < ONE_G_TOL;

    const bool ballistic = ballisticHold.update(nearZeroG || descentRate > DROGUE_RATE_MAX, t, DESCENT_HOLD);
    const bool drogue = drogueHold.update(nearOneG && descentRate >= DROGUE_RATE_MIN && descentRate <= DROGUE_RATE_MAX, t, DESCENT_HOLD);
    const bool mainChute = mainHold.update(nearOneG && descentRate >= MAIN_RATE_MIN && descentRate <= MAIN_RATE_MAX, t, DESCENT_HOLD);

    if (ballistic && state != STATE_BALLISTIC) {
        enter(STATE_BALLISTIC);
    } else if (drogue && state != STATE_DROGUE) {
        enter(STATE_DROGUE);
    } else if (mainChute && state != STATE_MAIN) {
        enter(STATE_MAIN);
    }
}

void FlightStateMachine::enter(FlightState next) {
    state = next;
    burnHold.reset();
    coastHold.reset();
    ballisticHold.reset();
    drogueHold.reset();
    mainHold.reset();
}

/**
 * @brief  Add a baro sample and refit climb rate and smoothed altitude over the last BARO_WINDOW seconds
 */
void FlightStateMachine::pushBaro(double t, double alt) {
    baroT[baroHead] = t;
    baroH[baroHead] = alt;
    baroHead = (baroHead + 1) % BARO_BUF;
    if (baroCount < BARO_BUF) { baroCount++; }

    // least-squares line through the samples, with time measured relative to the newest sample
    double sumT = 0.0, sumH = 0.0, sumTT = 0.0, sumTH = 0.0;
    int n = 0;
    for (int i = 0; i < baroCount; i++) {
        const int idx = (baroHead - 1 - i + BARO_BUF) % BARO_BUF;
        const double ti = baroT[idx] - t;
        if (ti < -BARO_WINDOW) { break; }
        sumT += ti;
        sumH += baroH[idx];
        sumTT += ti * ti;
        sumTH += ti * baroH[idx];
        n++;
    }

    if (n >= BARO_MIN_SAMPLES) {
        const double den = n * sumTT - sumT * sumT;
        if (den > 1e-9) {
            baroRate = (n * sumTH - sumT * sumH) / den;
            baroAltAGL = (sumH - baroRate * sumT) / n; // fitted altitude at the newest sample
            return;
        }
    }
    baroAltAGL = alt;
}
