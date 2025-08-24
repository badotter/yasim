// main.cpp - FlightGear WASM implementation with Version support
#include <emscripten/emscripten.h>
#include <cmath>
#include <cstdio>
#include <string>

// Include FlightGear-compatible libraries
extern "C" {
#include "ls_matrix.h"
#include "vector_math.h"
#include "flightgear_state.h"
}

#include "yasim-common.hpp"
#include "Math.hpp"
#include "Vector.hpp"
#include "Version.hpp"  // Add Version support

// Global flight state for persistent simulation
static FlightGearState g_flight_state;
static int g_state_initialized = 0;

// Global version instance
static yasim::Version g_version;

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
// Version Testing Functions
// ============================

EMSCRIPTEN_KEEPALIVE
void test_version_system() {
    printf("=== YASim Version System Test ===\n");
    
    // Test default version
    printf("Default version: %d\n", g_version.getVersion());
    
    // Test setting version by string
    g_version.setVersion("2017.2");
    printf("After setting '2017.2': %d\n", g_version.getVersion());
    
    // Test version comparisons
    bool is_current = g_version.isVersionOrNewer(yasim::YASIM_VERSION::CURRENT);
    bool is_original = g_version.isVersion(yasim::YASIM_VERSION::ORIGINAL);
    
    printf("Is version or newer than CURRENT: %s\n", is_current ? "true" : "false");
    printf("Is exactly ORIGINAL version: %s\n", is_original ? "true" : "false");
    
    // Test version name lookup
    std::string version_name = yasim::Version::getName(yasim::YASIM_VERSION::V_2017_2);
    printf("Version name for V_2017_2: %s\n", version_name.c_str());
}

EMSCRIPTEN_KEEPALIVE
int get_yasim_version() {
    return g_version.getVersion();
}

EMSCRIPTEN_KEEPALIVE
void set_yasim_version(const char* version_string) {
    g_version.setVersion(version_string);
}

EMSCRIPTEN_KEEPALIVE
int is_yasim_version_or_newer(int version_enum) {
    yasim::YASIM_VERSION target = static_cast<yasim::YASIM_VERSION>(version_enum);
    return g_version.isVersionOrNewer(target) ? 1 : 0;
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
    
    return (result == 0) ? trace : -1.0;
}

EMSCRIPTEN_KEEPALIVE
double test_matrix_multiply() {
    double **mata = nr_matrix(1, 2, 1, 2);
    double **matb = nr_matrix(1, 2, 1, 2);
    double **result = nr_matrix(1, 2, 1, 2);
    
    if (!mata || !matb || !result) {
        printf("Matrix allocation failed in multiply test\n");
        return -1.0;
    }
    
    // Simple 2x2 matrices
    mata[1][1] = 1.0; mata[1][2] = 2.0;
    mata[2][1] = 3.0; mata[2][2] = 4.0;
    
    matb[1][1] = 2.0; matb[1][2] = 0.0;
    matb[2][1] = 1.0; matb[2][2] = 2.0;
    
    nr_multmat(mata, 2, matb, 2, result);
    
    // Sum of result matrix elements for verification
    double sum = result[1][1] + result[1][2] + result[2][1] + result[2][2];
    
    nr_free_matrix(mata, 1, 2, 1, 2);
    nr_free_matrix(matb, 1, 2, 1, 2);
    nr_free_matrix(result, 1, 2, 1, 2);
    
    return sum;
}

EMSCRIPTEN_KEEPALIVE
int test_matrix_library() {
    printf("Testing matrix library initialization...\n");
    
    double **test_matrix = nr_matrix(1, 2, 1, 2);
    if (!test_matrix) {
        printf("Matrix allocation failed\n");
        return 0;
    }
    
    test_matrix[1][1] = 1.0;
    test_matrix[2][2] = 2.0;
    
    nr_free_matrix(test_matrix, 1, 2, 1, 2);
    printf("Matrix library test passed\n");
    return 1;
}

// ============================
// Vector Math Tests 
// ============================

EMSCRIPTEN_KEEPALIVE
double test_vector_operations() {
    double vec1[3] = {1.0, 2.0, 3.0};
    double vec2[3] = {4.0, 5.0, 6.0};
    double result[3];
    
    vector_add(vec1, vec2, result);
    double sum = result[0] + result[1] + result[2];
    
    return sum; // Should be 21.0
}

EMSCRIPTEN_KEEPALIVE
double test_vector_cross_product() {
    double vec1[3] = {1.0, 0.0, 0.0};
    double vec2[3] = {0.0, 1.0, 0.0};
    double result[3];
    
    vector_cross(vec1, vec2, result);
    
    // Result should be (0, 0, 1)
    return result[2]; // Should be 1.0
}

// ============================
// FlightGear State Management
// ============================

EMSCRIPTEN_KEEPALIVE
void initialize_flight_state() {
    if (!g_state_initialized) {
        init_flightgear_state(&g_flight_state);
        g_state_initialized = 1;
        printf("FlightGear state initialized\n");
        
        // Also test version system during initialization
        test_version_system();
    }
}

EMSCRIPTEN_KEEPALIVE
void update_flight_state(double dt) {
    if (!g_state_initialized) {
        initialize_flight_state();
    }
    
    update_flightgear_state(&g_flight_state, dt);
}

EMSCRIPTEN_KEEPALIVE
double get_flight_altitude() {
    return g_state_initialized ? g_flight_state.altitude : 0.0;
}

EMSCRIPTEN_KEEPALIVE
double get_flight_speed() {
    return g_state_initialized ? g_flight_state.airspeed : 0.0;
}

EMSCRIPTEN_KEEPALIVE
void set_flight_controls(double aileron, double elevator, double rudder, double throttle) {
    if (g_state_initialized) {
        g_flight_state.aileron = aileron;
        g_flight_state.elevator = elevator;
        g_flight_state.rudder = rudder;
        g_flight_state.throttle = throttle;
    }
}

} // extern "C"