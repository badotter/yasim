// main.cpp - FlightGear WASM implementation with real flight state
#include <emscripten/emscripten.h>
#include <cmath>
#include <cstdio>

// Include FlightGear-compatible libraries
extern "C" {
#include "ls_matrix.h"
#include "vector_math.h"
#include "flightgear_state.h"
}

// Global flight state for persistent simulation
static FlightGearState g_flight_state;
static int g_state_initialized = 0;

// Wrap all WASM exports in extern "C" to prevent name mangling
extern "C" {
    
// ============================
// Basic Math Functions (for testing)
// ============================

EMSCRIPTEN_KEEPALIVE
double add(double a, double b) {
    return a + b;
}

EMSCRIPTEN_KEEPALIVE
double multiply(double a, double b) {
    return a * b;
}

EMSCRIPTEN_KEEPALIVE
double distance3d(double x1, double y1, double z1, double x2, double y2, double z2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    double dz = z2 - z1;
    return sqrt(dx*dx + dy*dy + dz*dz);
}

EMSCRIPTEN_KEEPALIVE
double vector_magnitude(double x, double y, double z) {
    return sqrt(x*x + y*y + z*z);
}

EMSCRIPTEN_KEEPALIVE
double update_altitude(double current_alt, double climb_rate, double dt) {
    return current_alt + (climb_rate * dt);
}

EMSCRIPTEN_KEEPALIVE
int get_magic_number() {
    return 42;
}

// ============================
// Matrix Library Tests
// ============================

EMSCRIPTEN_KEEPALIVE
double test_matrix_inversion() {
    double **mat1 = nr_matrix(1, 3, 1, 3);
    double **mat2 = nr_matrix(1, 3, 1, 3);
    
    if (!mat1 || !mat2) {
        printf("Matrix allocation failed\n");
        return -1.0;
    }
    
    // Create a simple invertible 3x3 matrix
    mat1[1][1] = 4.0; mat1[1][2] = 2.0; mat1[1][3] = 1.0;
    mat1[2][1] = 3.0; mat1[2][2] = 3.0; mat1[2][3] = 1.0;
    mat1[3][1] = 2.0; mat1[3][2] = 1.0; mat1[3][3] = 1.0;
    
    nr_copymat(mat1, 3, mat2);
    
    int result = nr_gaussj(mat2, 3, 0, 0);
    
    double trace = 0.0;
    if (result == 0) {
        trace = mat2[1][1] + mat2[2][2] + mat2[3][3];
    }
    
    nr_free_matrix(mat1, 1, 3, 1, 3);
    nr_free_matrix(mat2, 1, 3, 1, 3);
    
    return (result == 0) ? trace : -999.0;
}

EMSCRIPTEN_KEEPALIVE
double test_matrix_multiply() {
    double **a = nr_matrix(1, 2, 1, 2);
    double **b = nr_matrix(1, 2, 1, 2);
    double **c = nr_matrix(1, 2, 1, 2);
    
    if (!a || !b || !c) return -1.0;
    
    a[1][1] = 1.0; a[1][2] = 2.0;
    a[2][1] = 3.0; a[2][2] = 4.0;
    
    b[1][1] = 2.0; b[1][2] = 0.0;
    b[2][1] = 1.0; b[2][2] = 2.0;
    
    nr_multmat(a, 2, b, c);
    
    double sum = c[1][1] + c[1][2] + c[2][1] + c[2][2];
    
    nr_free_matrix(a, 1, 2, 1, 2);
    nr_free_matrix(b, 1, 2, 1, 2);
    nr_free_matrix(c, 1, 2, 1, 2);
    
    return sum;
}

// ============================
// Vector Math Tests
// ============================

EMSCRIPTEN_KEEPALIVE
int test_vector_operations() {
    printf("Testing vector operations...\n");
    
    double a[3] = {1.0, 2.0, 3.0};
    double b[3] = {4.0, 5.0, 6.0};
    double result[3];
    
    vec3_add(a, b, result);
    printf("Vec add: [%.1f, %.1f, %.1f]\n", result[0], result[1], result[2]);
    
    vec3_cross(a, b, result);
    printf("Cross product: [%.1f, %.1f, %.1f]\n", result[0], result[1], result[2]);
    
    double mag = vec3_magnitude(a);
    printf("Magnitude: %.3f\n", mag);
    
    return 1;
}

EMSCRIPTEN_KEEPALIVE
double test_coordinate_conversion() {
    printf("Testing coordinate conversions...\n");
    
    GeodeticPosition geod;
    geod.latitude_rad = deg_to_rad(37.7749);
    geod.longitude_rad = deg_to_rad(-122.4194);
    geod.altitude_m = 100.0;
    
    CartesianPosition cart;
    geodetic_to_cartesian(&geod, &cart);
    
    printf("SF Geodetic: lat=%.4f°, lon=%.4f°, alt=%.1fm\n",
           rad_to_deg(geod.latitude_rad), rad_to_deg(geod.longitude_rad), geod.altitude_m);
    printf("SF Cartesian: x=%.1f, y=%.1f, z=%.1f\n", cart.x, cart.y, cart.z);
    
    GeodeticPosition geod2;
    cartesian_to_geodetic(&cart, &geod2);
    
    double lat_error = fabs(geod.latitude_rad - geod2.latitude_rad);
    double lon_error = fabs(geod.longitude_rad - geod2.longitude_rad);
    double alt_error = fabs(geod.altitude_m - geod2.altitude_m);
    
    printf("Conversion errors: lat=%.6f°, lon=%.6f°, alt=%.3fm\n",
           rad_to_deg(lat_error), rad_to_deg(lon_error), alt_error);
    
    return rad_to_deg(lat_error) + rad_to_deg(lon_error) + alt_error;
}

EMSCRIPTEN_KEEPALIVE
double test_rotation_matrices() {
    printf("Testing rotation matrices...\n");
    
    double roll = deg_to_rad(10.0);
    double pitch = deg_to_rad(5.0);
    double yaw = deg_to_rad(15.0);
    
    printf("Original: roll=%.1f°, pitch=%.1f°, yaw=%.1f°\n",
           rad_to_deg(roll), rad_to_deg(pitch), rad_to_deg(yaw));
    
    double rotation[3][3];
    euler_to_rotation_matrix(roll, pitch, yaw, rotation);
    
    printf("Rotation matrix:\n");
    printf("  [%.3f  %.3f  %.3f]\n", rotation[0][0], rotation[0][1], rotation[0][2]);
    printf("  [%.3f  %.3f  %.3f]\n", rotation[1][0], rotation[1][1], rotation[1][2]);
    printf("  [%.3f  %.3f  %.3f]\n", rotation[2][0], rotation[2][1], rotation[2][2]);
    
    double roll2, pitch2, yaw2;
    rotation_matrix_to_euler(rotation, &roll2, &pitch2, &yaw2);
    
    printf("Recovered: roll=%.1f°, pitch=%.1f°, yaw=%.1f°\n", 
           rad_to_deg(roll2), rad_to_deg(pitch2), rad_to_deg(yaw2));
    
    double error = fabs(roll - roll2) + fabs(pitch - pitch2) + fabs(yaw - yaw2);
    return rad_to_deg(error);
}

// ============================
// FlightGear State Tests
// ============================

EMSCRIPTEN_KEEPALIVE
int init_flight_state() {
    printf("Initializing FlightGear flight state...\n");
    
    fg_state_init(&g_flight_state);
    g_state_initialized = 1;
    
    printf("Flight state initialized at San Francisco\n");
    fg_state_print("Initial State", &g_flight_state);
    
    return 1;
}

EMSCRIPTEN_KEEPALIVE
double test_flight_state_basic() {
    if (!g_state_initialized) {
        init_flight_state();
    }
    
    printf("Testing basic flight state operations...\n");
    
    // Test position setting
    fg_state_set_geodetic_position(&g_flight_state, 
                                   deg_to_rad(34.0522),   // LAX latitude
                                   deg_to_rad(-118.2437), // LAX longitude
                                   500.0);                // 500m altitude
    
    // Test velocity setting
    fg_state_set_body_velocities(&g_flight_state, 150.0, 0.0, -10.0); // 150 fps forward, 10 fps climb
    
    // Test attitude setting
    fg_state_set_euler_angles(&g_flight_state, 
                              deg_to_rad(5.0),   // 5° right bank
                              deg_to_rad(3.0),   // 3° nose up
                              deg_to_rad(90.0)); // heading east
    
    // Update derived parameters
    fg_state_update_derived(&g_flight_state);
    
    printf("Updated flight state:\n");
    fg_state_print("Test State", &g_flight_state);
    
    return g_flight_state.v_true_kts; // Return airspeed as verification
}

EMSCRIPTEN_KEEPALIVE
double test_flight_dynamics() {
    if (!g_state_initialized) {
        init_flight_state();
    }
    
    printf("Testing flight dynamics calculations...\n");
    
    // Set up a realistic flight scenario
    fg_state_set_geodetic_position(&g_flight_state, 
                                   deg_to_rad(37.7749),   // SF
                                   deg_to_rad(-122.4194), 
                                   1000.0);               // 1000m cruise altitude
    
    // Set cruise flight conditions
    fg_state_set_body_velocities(&g_flight_state, 250.0, 5.0, 0.0); // 250 fps, slight crosswind
    fg_state_set_euler_angles(&g_flight_state, deg_to_rad(2.0), deg_to_rad(1.0), deg_to_rad(45.0));
    
    // Set atmospheric conditions
    fg_state_set_atmosphere(&g_flight_state, 1800.0, 500.0, 0.0018); // High altitude conditions
    
    // Set wind conditions
    fg_state_set_wind_local(&g_flight_state, 10.0, 15.0, 0.0); // 10 fps north, 15 fps east wind
    
    // Update all derived parameters
    fg_state_update_derived(&g_flight_state);
    
    printf("Flight dynamics test results:\n");
    printf("True airspeed: %.1f kts\n", g_flight_state.v_true_kts);
    printf("Ground speed: %.1f fps\n", g_flight_state.v_ground_speed);
    printf("Mach number: %.3f\n", g_flight_state.mach_number);
    printf("Angle of attack: %.1f°\n", rad_to_deg(g_flight_state.alpha));
    printf("Sideslip angle: %.1f°\n", rad_to_deg(g_flight_state.beta));
    printf("Load factor: %.2f g\n", g_flight_state.nlf);
    
    return g_flight_state.mach_number; // Return Mach number for verification
}

EMSCRIPTEN_KEEPALIVE
double test_flight_integration() {
    if (!g_state_initialized) {
        init_flight_state();
    }
    
    printf("Testing flight state integration...\n");
    
    // Set initial conditions
    fg_state_set_geodetic_position(&g_flight_state, 
                                   deg_to_rad(37.7749), deg_to_rad(-122.4194), 1000.0);
    fg_state_set_body_velocities(&g_flight_state, 200.0, 0.0, -20.0); // Climbing flight
    fg_state_set_euler_angles(&g_flight_state, 0.0, deg_to_rad(5.0), deg_to_rad(90.0));
    
    // Set acceleration (simulating engine thrust and lift)
    g_flight_state.v_dot_body_v[0] = 2.0;   // Forward acceleration
    g_flight_state.v_dot_body_v[1] = 0.0;   // No side acceleration
    g_flight_state.v_dot_body_v[2] = -1.0;  // Upward acceleration (climbing)
    
    printf("Initial state:\n");
    fg_state_print("Before Integration", &g_flight_state);
    
    // Simulate 10 seconds of flight
    double dt = 0.1; // 100ms time step
    for (int i = 0; i < 100; i++) {
        // Integrate velocity and position
        fg_state_integrate_velocity(&g_flight_state, dt);
        fg_state_integrate_position(&g_flight_state, dt);
        
        // Update derived parameters every few steps
        if (i % 10 == 0) {
            fg_state_update_derived(&g_flight_state);
        }
    }
    
    printf("After 10 seconds of integration:\n");
    fg_state_print("After Integration", &g_flight_state);
    
    return g_flight_state.geodetic_position_v.altitude_m; // Return final altitude
}

EMSCRIPTEN_KEEPALIVE
double test_comprehensive_flight() {
    printf("Running comprehensive flight test...\n");
    
    // Initialize fresh state
    fg_state_init(&g_flight_state);
    
    // Set takeoff conditions at San Francisco Airport (KSFO)
    fg_state_set_geodetic_position(&g_flight_state, 
                                   deg_to_rad(37.6213), deg_to_rad(-122.3790), 4.0); // KSFO elevation
    
    // Initial takeoff roll
    fg_state_set_body_velocities(&g_flight_state, 80.0, 0.0, 0.0); // 80 fps ground roll
    fg_state_set_euler_angles(&g_flight_state, 0.0, 0.0, deg_to_rad(280.0)); // Runway 28L heading
    
    // Standard atmosphere at sea level
    fg_state_set_atmosphere(&g_flight_state, 2116.22, 518.67, 0.002377);
    
    // Light wind
    fg_state_set_wind_local(&g_flight_state, 5.0, -8.0, 0.0);
    
    printf("Takeoff conditions set\n");
    fg_state_print("Takeoff", &g_flight_state);
    
    // Simulate rotation and initial climb
    fg_state_set_body_velocities(&g_flight_state, 120.0, 0.0, -15.0); // Rotation speed, initial climb
    fg_state_set_euler_angles(&g_flight_state, 0.0, deg_to_rad(8.0), deg_to_rad(280.0)); // Rotate
    
    fg_state_update_derived(&g_flight_state);
    
    printf("After rotation:\n");
    printf("Airspeed: %.1f kts, AoA: %.1f°, Climb rate: %.1f fps\n",
           g_flight_state.v_true_kts, rad_to_deg(g_flight_state.alpha), g_flight_state.climb_rate);
    
    // Simulate climb to cruise
    for (int phase = 0; phase < 3; phase++) {
        switch (phase) {
            case 0: // Initial climb
                fg_state_set_body_velocities(&g_flight_state, 180.0, 0.0, -25.0);
                fg_state_set_geodetic_position(&g_flight_state, 
                    deg_to_rad(37.7), deg_to_rad(-122.5), 500.0);
                break;
            case 1: // Continued climb
                fg_state_set_body_velocities(&g_flight_state, 220.0, 0.0, -15.0);
                fg_state_set_geodetic_position(&g_flight_state, 
                    deg_to_rad(37.8), deg_to_rad(-122.6), 2000.0);
                break;
            case 2: // Cruise level off
                fg_state_set_body_velocities(&g_flight_state, 250.0, 0.0, 0.0);
                fg_state_set_geodetic_position(&g_flight_state, 
                    deg_to_rad(38.0), deg_to_rad(-122.8), 3000.0);
                fg_state_set_euler_angles(&g_flight_state, 0.0, deg_to_rad(2.0), deg_to_rad(320.0));
                break;
        }
        
        fg_state_update_derived(&g_flight_state);
        
        printf("Phase %d - Alt: %.0fm, Speed: %.0fkts, AoA: %.1f°\n",
               phase + 1, g_flight_state.geodetic_position_v.altitude_m,
               g_flight_state.v_true_kts, rad_to_deg(g_flight_state.alpha));
    }
    
    printf("Comprehensive flight test complete!\n");
    char summary[256];
    fg_state_summary(&g_flight_state, summary, sizeof(summary));
    printf("Final state: %s\n", summary);
    
    return g_flight_state.geodetic_position_v.altitude_m;
}

// ============================
// Real-time Flight Simulation
// ============================

EMSCRIPTEN_KEEPALIVE
double step_flight_simulation(double dt) {
    if (!g_state_initialized) {
        init_flight_state();
        
        // Set up for continuous simulation
        fg_state_set_geodetic_position(&g_flight_state, 
                                       deg_to_rad(37.7749), deg_to_rad(-122.4194), 1000.0);
        fg_state_set_body_velocities(&g_flight_state, 200.0, 0.0, 0.0);
        fg_state_set_euler_angles(&g_flight_state, 0.0, deg_to_rad(3.0), deg_to_rad(45.0));
    }
    
    // Simple physics: maintain level flight with slight variations
    static double time_accumulator = 0.0;
    time_accumulator += dt;
    
    // Add some realistic flight dynamics
    double altitude_variation = sin(time_accumulator * 0.1) * 2.0; // Gentle altitude oscillation
    double heading_variation = cos(time_accumulator * 0.05) * 0.5; // Slight heading changes
    
    // Update accelerations (simplified flight model)
    g_flight_state.v_dot_body_v[0] = altitude_variation * 0.1;      // Forward accel variation
    g_flight_state.v_dot_body_v[2] = -altitude_variation;           // Vertical acceleration
    g_flight_state.euler_rates_v[2] = heading_variation * 0.01;     // Gentle turns
    
    // Integrate the flight state
    fg_state_integrate_velocity(&g_flight_state, dt);
    fg_state_integrate_position(&g_flight_state, dt);
    fg_state_update_derived(&g_flight_state);
    
    return g_flight_state.geodetic_position_v.altitude_m;
}

EMSCRIPTEN_KEEPALIVE
double get_current_airspeed() {
    return g_state_initialized ? g_flight_state.v_true_kts : 0.0;
}

EMSCRIPTEN_KEEPALIVE
double get_current_altitude() {
    return g_state_initialized ? g_flight_state.geodetic_position_v.altitude_m : 0.0;
}

EMSCRIPTEN_KEEPALIVE
double get_current_heading() {
    return g_state_initialized ? rad_to_deg(g_flight_state.euler_angles_v[2]) : 0.0;
}

} // extern "C"