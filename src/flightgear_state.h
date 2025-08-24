// flightgear_state.h - FlightGear-compatible flight state structure for WASM
#ifndef FLIGHTGEAR_STATE_H
#define FLIGHTGEAR_STATE_H

#include "vector_math.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================
// FlightGear Flight State Structure
// This matches FlightGear's actual _state structure from FGInterface
// ============================

typedef struct {
    // ============================
    // Position and Orientation
    // ============================
    
    // Position vectors (3D)
    double d_cg_rp_body_v[3];        // CG relative to reference point in body frame
    GeodeticPosition geodetic_position_v;  // Latitude, longitude, altitude
    CartesianPosition cartesian_position_v; // ECEF cartesian coordinates
    double geocentric_position_v[3];  // Geocentric coordinates [lat, lon, radius]
    double euler_angles_v[3];         // Roll, pitch, yaw (phi, theta, psi)
    
    // ============================
    // Velocities and Accelerations  
    // ============================
    
    // Velocity vectors (3D)
    double v_dot_local_v[3];          // Local frame acceleration
    double v_dot_body_v[3];           // Body frame acceleration  
    double v_local_v[3];              // Velocity in local/earth frame [north, east, down]
    double v_local_rel_ground_v[3];   // Velocity relative to ground
    double v_local_airmass_v[3];      // Local airmass velocity (wind)
    double v_body_v[3];               // Velocity in body frame [u, v, w]
    
    // Acceleration vectors (3D)
    double a_cg_body_v[3];            // Linear acceleration at CG in body frame
    double a_pilot_body_v[3];         // Acceleration at pilot position
    double n_cg_body_v[3];            // G-force vector at CG
    
    // Angular rates (3D)
    double omega_body_v[3];           // Angular velocity in body frame [p, q, r]
    double euler_rates_v[3];          // Euler angle rates [phi_dot, theta_dot, psi_dot]
    double geocentric_rates_v[3];     // Geocentric angular rates
    
    // ============================
    // Flight Parameters
    // ============================
    
    // Airspeed and related
    double v_rel_wind;                // Relative wind speed (ft/s)
    double v_true_kts;                // True airspeed (knots)
    double v_ground_speed;            // Ground speed (ft/s)
    double v_equiv_kts;               // Equivalent airspeed (knots)
    double v_calibrated_kts;          // Calibrated airspeed (knots)
    double mach_number;               // Mach number
    
    // Flight path angles
    double alpha;                     // Angle of attack (radians)
    double beta;                      // Sideslip angle (radians)
    double gamma_vert_rad;            // Flight path angle (radians)
    double climb_rate;                // Rate of climb (ft/s)
    double track;                     // Track angle (radians)
    double path;                      // Path angle (radians)
    
    // ============================
    // Environmental Conditions
    // ============================
    
    double density;                   // Air density (slugs/ft³)
    double static_pressure;           // Static pressure (lbs/ft²)
    double total_pressure;            // Total pressure (lbs/ft²)
    double dynamic_pressure;          // Dynamic pressure (lbs/ft²)
    double static_temperature;        // Static temperature (°R)
    double total_temperature;         // Total temperature (°R)
    
    // ============================
    // Earth and Position Info
    // ============================
    
    double sea_level_radius;          // Earth radius at sea level (ft)
    double earth_position_angle;      // Earth position angle (radians)
    double runway_altitude;           // Ground elevation (ft)
    double altitude_agl;              // Altitude above ground level (ft)
    
    // ============================
    // Load Factor
    // ============================
    
    double nlf;                       // Normal load factor (g's)
    
} FlightGearState;

// ============================
// Flight State Management Functions
// ============================

// Initialize flight state to default values
void fg_state_init(FlightGearState* state);

// Copy flight state
void fg_state_copy(const FlightGearState* src, FlightGearState* dest);

// Validate flight state (check for NaN values)
int fg_state_is_valid(const FlightGearState* state);

// Update derived parameters from primary state
void fg_state_update_derived(FlightGearState* state);

// ============================
// Position Updates
// ============================

// Set geodetic position and update related coordinates
void fg_state_set_geodetic_position(FlightGearState* state, double lat_rad, double lon_rad, double alt_m);

// Set cartesian position and update related coordinates  
void fg_state_set_cartesian_position(FlightGearState* state, double x, double y, double z);

// Set Euler angles (roll, pitch, yaw in radians)
void fg_state_set_euler_angles(FlightGearState* state, double phi, double theta, double psi);

// ============================
// Velocity Updates
// ============================

// Set body frame velocities [u, v, w] in ft/s
void fg_state_set_body_velocities(FlightGearState* state, double u, double v, double w);

// Set local frame velocities [north, east, down] in ft/s
void fg_state_set_local_velocities(FlightGearState* state, double north, double east, double down);

// Set angular rates [p, q, r] in rad/s
void fg_state_set_angular_rates(FlightGearState* state, double p, double q, double r);

// ============================
// Environmental Updates
// ============================

// Set atmospheric conditions
void fg_state_set_atmosphere(FlightGearState* state, double pressure_lbsft2, double temp_rankine, double density_slugft3);

// Set wind conditions in local frame
void fg_state_set_wind_local(FlightGearState* state, double wind_north, double wind_east, double wind_down);

// ============================
// Flight Parameter Calculations
// ============================

// Calculate airspeed parameters from velocity
void fg_state_calculate_airspeeds(FlightGearState* state);

// Calculate angle of attack and sideslip from velocities
void fg_state_calculate_flow_angles(FlightGearState* state);

// Calculate load factors from accelerations
void fg_state_calculate_load_factors(FlightGearState* state);

// Update all derived flight parameters
void fg_state_update_flight_params(FlightGearState* state);

// ============================
// Coordinate Transformations
// ============================

// Transform velocity from body to local frame
void fg_state_body_to_local_velocity(const FlightGearState* state, const double body_vel[3], double local_vel[3]);

// Transform velocity from local to body frame
void fg_state_local_to_body_velocity(const FlightGearState* state, const double local_vel[3], double body_vel[3]);

// Update position from velocity (integration step)
void fg_state_integrate_position(FlightGearState* state, double dt);

// Update velocity from acceleration (integration step)
void fg_state_integrate_velocity(FlightGearState* state, double dt);

// ============================
// Debugging and Utilities
// ============================

// Print flight state for debugging
void fg_state_print(const char* label, const FlightGearState* state);

// Get state summary as string
void fg_state_summary(const FlightGearState* state, char* buffer, int buffer_size);

// Convert between units (ft/s <-> m/s, ft <-> m, etc.)
double fg_convert_fps_to_mps(double fps);
double fg_convert_mps_to_fps(double mps);
double fg_convert_feet_to_meters(double feet);
double fg_convert_meters_to_feet(double meters);

#ifdef __cplusplus
}
#endif

#endif // FLIGHTGEAR_STATE_H