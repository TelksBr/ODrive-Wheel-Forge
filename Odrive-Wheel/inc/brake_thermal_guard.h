#ifndef BRAKE_THERMAL_GUARD_H_
#define BRAKE_THERMAL_GUARD_H_

// Continuous brake-resistor overheat / stuck-ramp protection (8 kHz ISR-safe).
//
// Prevents brake resistor thermal runaway when `enable_dc_bus_overvoltage_ramp`
// fires continuously due to a miscalibrated `sys.vbusdiv`, stale NVM ramp_start
// after a firmware update, or a PSU voltage above ramp_start:
//   1. Idle-ramp guard: when NO motor is armed, motor regeneration is zero.
//      Sustained brake_duty > 5% for >= 0.5 s cannot be real regen -> trip.
//   2. Thermal duty-seconds integrator: even while armed, real FFB regen slams
//      last ~50-300 ms. Sustained duty above 25% accumulating >= 1.5 duty-s
//      (~2.1 s at 95% duty, ~3.3 s at 70% duty) -> trip before overheat.
struct BrakeThermalGuard {
    static constexpr float IDLE_RAMP_DUTY_THRESH     = 0.05f;
    static constexpr float IDLE_RAMP_TRIP_SECONDS    = 0.50f;
    static constexpr float SAFE_CONTINUOUS_DUTY      = 0.25f;
    static constexpr float THERMAL_TRIP_DUTY_SECONDS = 1.50f;

    float idle_ramp_seconds_ = 0.0f;
    float thermal_duty_seconds_ = 0.0f;

    void reset() {
        idle_ramp_seconds_ = 0.0f;
        thermal_duty_seconds_ = 0.0f;
    }

    // Returns true if brake resistor must be disarmed immediately to prevent overheat.
    bool step(float brake_duty, bool any_motor_armed, float dt_seconds) {
        if (dt_seconds <= 0.0f) {
            return false;
        }

        if (!any_motor_armed && brake_duty > IDLE_RAMP_DUTY_THRESH) {
            idle_ramp_seconds_ += dt_seconds;
            if (idle_ramp_seconds_ >= IDLE_RAMP_TRIP_SECONDS) {
                return true;
            }
        } else if (idle_ramp_seconds_ > 0.0f) {
            idle_ramp_seconds_ -= dt_seconds;
            if (idle_ramp_seconds_ < 0.0f) {
                idle_ramp_seconds_ = 0.0f;
            }
        }

        thermal_duty_seconds_ += (brake_duty - SAFE_CONTINUOUS_DUTY) * dt_seconds;
        if (thermal_duty_seconds_ < 0.0f) {
            thermal_duty_seconds_ = 0.0f;
        }
        return thermal_duty_seconds_ >= THERMAL_TRIP_DUTY_SECONDS;
    }
};

#endif
