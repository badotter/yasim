// flightgear_state.c - Implementation of FlightGear-compatible flight state
#include "flightgear_state.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

// Constants
#define SG_FEET_TO_METER 0.3048
#define SG_METER_TO_FEET 3.28084
#define KNOTS_TO_FPS 1.68781
#define FPS_TO_KNOTS 0.592484
#define SLUGS_TO_KG 14.5939
#define LBS_TO_NEWTONS 4.44822

// ============================
// Flight State Management
// ============================

void fg_state_init(FlightGearState* state) {
    memset(state, 0, sizeof(FlightGearState));
    
    // Initialize position to a reasonable default (San Francisco)
    state->geodetic_position_v.latitude_rad = deg_to_rad(37.7749);
    state->geodetic_position_v.longitude_rad = deg_to_rad(-122.4194);
    state->geodetic_position_v.altitude_m = 100.0;
    
    // Update cartesian position from geodetic
    geodetic_to_cartesian(&state->geodetic_position_v, &state->cartesian_position_v);
    
    // Set geocentric position
    state->geocentric_position_v[0] = state->geodetic_position_v.latitude_rad;
    state->geocentric_position_v[1] = state->geodetic_position_v.longitude_rad;
    state->geocentric_position_v[2] = EARTH_RADIUS_M + state->geodetic_position_v.altitude_m;
    
    // Initialize atmospheric conditions to sea level standard
    state->static_pressure = 2116.22;    // lbs/ft² (14.7 psi)
    state->static_temperature = 518.67;  // °R (59°F)
    state->density = 0.002377;           // slugs/ft³
    
    // Initialize earth parameters
    state->sea_level_radius = EARTH_RADIUS_M * SG_METER_TO_FEET;
    state->runway_altitude = fg_convert_meters_to_feet(state->geodetic_position_v.altitude_m);
    state->altitude_agl = 0.0;
    
    // Default load factor (1g level flight)
    state->nlf = 1.0;
}

void fg_state_copy(const FlightGearState* src, FlightGearState* dest) {
    memcpy(dest, src, sizeof(FlightGearState));
}

int fg_state_is_valid(const FlightGearState* state) {
    // Check for NaN in critical parameters
    if (is_nan_double(state->geodetic_position_v.latitude_rad) ||
        is_nan_double(state->geodetic_position_v.longitude_rad) ||
        is_nan_double(state->geodetic_position_v.altitude_m)) {
        return 0;
    }
    
    if (vec3_is_nan(state->v_body_v) || vec3_is_nan(state->euler_angles_v)) {
        return 0;
    }
    
    return 1;
}

void fg_state_update_derived(FlightGearState* state) {
    fg_state_calculate_airspeeds(state);
    fg_state_calculate_flow_angles(state);
    fg_state_calculate_load_factors(state);
    fg_state_update_flight_params(state);
}

// ============================
// Position Updates
// ============================

void fg_state_set_geodetic_position(FlightGearState* state, double lat_rad, double lon_rad, double alt_m) {
    state->geodetic_position_v.latitude_rad = lat_rad;
    state->geodetic_position_v.longitude_rad = lon_rad;
    state->geodetic_position_v.altitude_m = alt_m;
    
    // Update derived coordinates
    geodetic_to_cartesian(&state->geodetic_position_v, &state->cartesian_position_v);
    
    state->geocentric_position_v[0] = lat_rad;
    state->geocentric_position_v[1] = lon_rad;
    state->geocentric_position_v[2] = EARTH_RADIUS_M + alt_m;
    
    state->runway_altitude = fg_convert_meters_to_feet(alt_m);
}

void fg_state_set_cartesian_position(FlightGearState* state, double x, double y, double z) {
    state->cartesian_position_v.x = x;
    state->cartesian_position_v.y = y;
    state->cartesian_position_v.z = z;
    
    // Update derived coordinates
    cartesian_to_geodetic(&state->cartesian_position_v, &state->geodetic_position_v);
    
    state->geocentric_position_v[0] = state->geodetic_position_v.latitude_rad;
    state->geocentric_position_v[1] = state->geodetic_position_v.longitude_rad;
    state->geocentric_position_v[2] = EARTH_RADIUS_M + state->geodetic_position_v.altitude_m;
    
    state->runway_altitude = fg_convert_meters_to_feet(state->geodetic_position_v.altitude_m);
}

void fg_state_set_euler_angles(FlightGearState* state, double phi, double theta, double psi) {
    state->euler_angles_v[0] = wrap_angle(phi);    // Roll
    state->euler_angles_v[1] = wrap_angle(theta);  // Pitch  
    state->euler_angles_v[2] = wrap_angle(psi);    // Yaw
}

// ============================
// Velocity Updates
// ============================

void fg_state_set_body_velocities(FlightGearState* state, double u, double v, double w) {
    state->v_body_v[0] = u;  // Forward
    state->v_body_v[1] = v;  // Right
    state->v_body_v[2] = w;  // Down
    
    // Update local velocities
    fg_state_body_to_local_velocity(state, state->v_body_v, state->v_local_v);
}

void fg_state_set_local_velocities(FlightGearState* state, double north, double east, double down) {
    state->v_local_v[0] = north;
    state->v_local_v[1] = east;
    state->v_local_v[2] = down;
    
    // Update body velocities
    fg_state_local_to_body_velocity(state, state->v_local_v, state->v_body_v);
}

void fg_state_set_angular_rates(FlightGearState* state, double p, double q, double r) {
    state->omega_body_v[0] = p;  // Roll rate
    state->omega_body_v[1] = q;  // Pitch rate
    state->omega_body_v[2] = r;  // Yaw rate
}

// ============================
// Environmental Updates
// ============================

void fg_state_set_atmosphere(FlightGearState* state, double pressure_lbsft2, double temp_rankine, double density_slugft3) {
    state->static_pressure = pressure_lbsft2;
    state->static_temperature = temp_rankine;
    state->density = density_slugft3;
    
    // Calculate dynamic pressure: q = 0.5 * rho * V²
    double airspeed_fps = state->v_rel_wind;
    state->dynamic_pressure = 0.5 * density_slugft3 * airspeed_fps * airspeed_fps;
    state->total_pressure = pressure_lbsft2 + state->dynamic_pressure;
}

void fg_state_set_wind_local(FlightGearState* state, double wind_north, double wind_east, double wind_down) {
    state->v_local_airmass_v[0] = wind_north;
    state->v_local_airmass_v[1] = wind_east;
    state->v_local_airmass_v[2] = wind_down;
    
    // Calculate relative wind velocity
    state->v_local_rel_ground_v[0] = state->v_local_v[0] - wind_north;
    state->v_local_rel_ground_v[1] = state->v_local_v[1] - wind_east;
    state->v_local_rel_ground_v[2] = state->v_local_v[2] - wind_down;
}

// ============================
// Flight Parameter Calculations
// ============================

void fg_state_calculate_airspeeds(FlightGearState* state) {
    // Calculate relative wind velocity (body velocity relative to airmass)
    double rel_wind_body[3];
    double airmass_body[3];
    
    // Transform wind from local to body frame
    fg_state_local_to_body_velocity(state, state->v_local_airmass_v, airmass_body);
    
    // Relative wind = aircraft velocity - wind velocity
    vec3_subtract(state->v_body_v, airmass_body, rel_wind_body);
    
    // Calculate airspeed magnitude
    state->v_rel_wind = vec3_magnitude(rel_wind_body);
    
    // True airspeed in knots
    state->v_true_kts = state->v_rel_wind * FPS_TO_KNOTS;
    
    // Ground speed
    state->v_ground_speed = vec3_magnitude(state->v_local_v);
    
    // Calculate Mach number (speed of sound ≈ sqrt(γ * R * T))
    // For air: γ = 1.4, R = 1545 ft·lbf/(slug·°R)
    double speed_of_sound = sqrt(1.4 * 1545.0 * state->static_temperature);
    state->mach_number = state->v_rel_wind / speed_of_sound;
    
    // Simplified calibrated airspeed (assumes standard atmosphere)
    state->v_calibrated_kts = state->v_true_kts;
    state->v_equiv_kts = state->v_true_kts * sqrt(state->density / 0.002377); // Standard sea level density
}

void fg_state_calculate_flow_angles(FlightGearState* state) {
    double u = state->v_body_v[0];  // Forward velocity
    double v = state->v_body_v[1];  // Side velocity
    double w = state->v_body_v[2];  // Down velocity
    
    double airspeed = vec3_magnitude(state->v_body_v);
    
    if (airspeed > 1.0) {  // Avoid division by very small numbers
        // Angle of attack: α = atan(w/u)
        state->alpha = atan2(w, fabs(u) > 1e-6 ? u : 1e-6);
        
        // Sideslip angle: β = asin(v/V)
        double beta_sin = v / airspeed;
        beta_sin = clamp(beta_sin, -1.0, 1.0);  // Clamp to valid range for asin
        state->beta = asin(beta_sin);
    } else {
        state->alpha = 0.0;
        state->beta = 0.0;
    }
    
    // Flight path angle (climb angle)
    if (state->v_ground_speed > 1.0) {
        state->gamma_vert_rad = asin(-state->v_local_v[2] / state->v_ground_speed);
        state->climb_rate = -state->v_local_v[2];  // Down is positive in NED, climb is negative down
    } else {
        state->gamma_vert_rad = 0.0;
        state->climb_rate = 0.0;
    }
}

void fg_state_calculate_load_factors(FlightGearState* state) {
    // Normal load factor is the magnitude of acceleration in body Z direction
    // divided by gravitational acceleration
    double g = 32.174;  // ft/s² (standard gravity)
    
    // Calculate total acceleration magnitude
    double accel_mag = vec3_magnitude(state->a_cg_body_v);
    state->nlf = accel_mag / g;
    
    // Minimum load factor is 1g (unless in freefall)
    if (state->nlf < 0.1) state->nlf = 1.0;
}

void fg_state_update_flight_params(FlightGearState* state) {
    // Update track angle (ground track)
    if (state->v_ground_speed > 1.0) {
        state->track = atan2(state->v_local_v[1], state->v_local_v[0]);  // East, North
    }
    
    // Update altitude AGL (simplified - assumes flat ground)
    state->altitude_agl = fg_convert_meters_to_feet(state->geodetic_position_v.altitude_m) - state->runway_altitude;
    if (state->altitude_agl < 0.0) state->altitude_agl = 0.0;
}

// ============================
// Coordinate Transformations
// ============================

void fg_state_body_to_local_velocity(const FlightGearState* state, const double body_vel[3], double local_vel[3]) {
    body_to_earth_velocity(body_vel, 
                          state->euler_angles_v[0],  // Roll
                          state->euler_angles_v[1],  // Pitch  
                          state->euler_angles_v[2],  // Yaw
                          local_vel);
}

void fg_state_local_to_body_velocity(const FlightGearState* state, const double local_vel[3], double body_vel[3]) {
    double euler_angles[3] = {
        state->euler_angles_v[0],  // Roll
        state->euler_angles_v[1],  // Pitch
        state->euler_angles_v[2]   // Yaw
    };
    earth_to_body(local_vel, euler_angles, body_vel);
}

void fg_state_integrate_position(FlightGearState* state, double dt) {
    // Update position using local velocity
    update_position(&state->geodetic_position_v, state->v_local_v, dt);
    
    // Update derived coordinates
    geodetic_to_cartesian(&state->geodetic_position_v, &state->cartesian_position_v);
    state->geocentric_position_v[0] = state->geodetic_position_v.latitude_rad;
    state->geocentric_position_v[1] = state->geodetic_position_v.longitude_rad;
    state->geocentric_position_v[2] = EARTH_RADIUS_M + state->geodetic_position_v.altitude_m;
}

void fg_state_integrate_velocity(FlightGearState* state, double dt) {
    // Update local velocity from local acceleration
    for (int i = 0; i < 3; i++) {
        state->v_local_v[i] += state->v_dot_local_v[i] * dt;
    }
    
    // Update body velocity from body acceleration
    for (int i = 0; i < 3; i++) {
        state->v_body_v[i] += state->v_dot_body_v[i] * dt;
    }
    
    // Update angular rates (simplified)
    for (int i = 0; i < 3; i++) {
        state->euler_angles_v[i] += state->euler_rates_v[i] * dt;
    }
    
    // Wrap angles
    for (int i = 0; i < 3; i++) {
        state->euler_angles_v[i] = wrap_angle(state->euler_angles_v[i]);
    }
}

// ============================
// Debugging and Utilities
// ============================

void fg_state_print(const char* label, const FlightGearState* state) {
    printf("=== %s ===\n", label);
    printf("Position: %.6f°N, %.6f°W, %.1fm\n",
           rad_to_deg(state->geodetic_position_v.latitude_rad),
           -rad_to_deg(state->geodetic_position_v.longitude_rad),
           state->geodetic_position_v.altitude_m);
    printf("Attitude: roll=%.1f°, pitch=%.1f°, yaw=%.1f°\n",
           rad_to_deg(state->euler_angles_v[0]),
           rad_to_deg(state->euler_angles_v[1]),
           rad_to_deg(state->euler_angles_v[2]));
    printf("Airspeed: %.1f kts, Ground: %.1f fps, Mach: %.3f\n",
           state->v_true_kts, state->v_ground_speed, state->mach_number);
    printf("AoA: %.1f°, Sideslip: %.1f°, Load: %.1fg\n",
           rad_to_deg(state->alpha), rad_to_deg(state->beta), state->nlf);
    printf("Climb rate: %.1f fps, Track: %.1f°\n",
           state->climb_rate, rad_to_deg(state->track));
}

void fg_state_summary(const FlightGearState* state, char* buffer, int buffer_size) {
    snprintf(buffer, buffer_size,
             "Alt: %.0fm, Speed: %.0fkts, Hdg: %.0f°, AoA: %.1f°",
             state->geodetic_position_v.altitude_m,
             state->v_true_kts,
             rad_to_deg(state->euler_angles_v[2]),
             rad_to_deg(state->alpha));
}

// ============================
// Unit Conversions
// ============================

double fg_convert_fps_to_mps(double fps) {
    return fps * SG_FEET_TO_METER;
}

double fg_convert_mps_to_fps(double mps) {
    return mps * SG_METER_TO_FEET;
}

double fg_convert_feet_to_meters(double feet) {
    return feet * SG_FEET_TO_METER;
}

double fg_convert_meters_to_feet(double meters) {
    return meters * SG_METER_TO_FEET;
}