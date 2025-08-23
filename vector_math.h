// vector_math.h - Vector and matrix math library for flight simulation
#ifndef VECTOR_MATH_H
#define VECTOR_MATH_H

#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// Constants
#define EARTH_RADIUS_M 6371000.0
#define PI 3.14159265358979323846
#define TWO_PI (2.0 * PI)
#define DEG_TO_RAD (PI / 180.0)
#define RAD_TO_DEG (180.0 / PI)

// ============================
// 3D Vector Operations
// ============================

// Add two 3D vectors: result = a + b
void vec3_add(const double a[3], const double b[3], double result[3]);

// Subtract two 3D vectors: result = a - b
void vec3_subtract(const double a[3], const double b[3], double result[3]);

// Scale 3D vector: result = scalar * v
void vec3_scale(const double v[3], double scalar, double result[3]);

// Dot product of two 3D vectors
double vec3_dot(const double a[3], const double b[3]);

// Cross product of two 3D vectors: result = a × b
void vec3_cross(const double a[3], const double b[3], double result[3]);

// Magnitude (length) of 3D vector
double vec3_magnitude(const double v[3]);

// Normalize 3D vector (make unit length)
void vec3_normalize(const double v[3], double result[3]);

// Copy 3D vector
void vec3_copy(const double src[3], double dest[3]);

// Set 3D vector components
void vec3_set(double v[3], double x, double y, double z);

// Distance between two 3D points
double vec3_distance(const double a[3], const double b[3]);

// ============================
// Matrix Operations (3x3)
// ============================

// Set 3x3 matrix to identity
void mat3_identity(double m[9]);

// Copy 3x3 matrix
void mat3_copy(const double src[9], double dest[9]);

// Multiply 3x3 matrix by vector: result = m * v
void mat3_vec3_mult(const double m[9], const double v[3], double result[3]);

// Multiply two 3x3 matrices: result = a * b
void mat3_mult(const double a[9], const double b[9], double result[9]);

// Transpose 3x3 matrix
void mat3_transpose(const double m[9], double result[9]);

// Create rotation matrix around X axis (roll)
void mat3_rotation_x(double angle_rad, double result[9]);

// Create rotation matrix around Y axis (pitch)
void mat3_rotation_y(double angle_rad, double result[9]);

// Create rotation matrix around Z axis (yaw/heading)
void mat3_rotation_z(double angle_rad, double result[9]);

// Create rotation matrix from Euler angles (roll, pitch, yaw)
void mat3_from_euler(double roll, double pitch, double yaw, double result[9]);

// Extract Euler angles from rotation matrix
void mat3_to_euler(const double m[9], double* roll, double* pitch, double* yaw);

// Convenience functions with different naming (for compatibility)
void euler_to_rotation_matrix(double roll, double pitch, double yaw, double rotation[3][3]);
void rotation_matrix_to_euler(const double rotation[3][3], double* roll, double* pitch, double* yaw);

// ============================
// Geographic Coordinate Systems
// ============================

// Geographic position structure
typedef struct {
    double latitude_rad;   // Latitude in radians
    double longitude_rad;  // Longitude in radians  
    double altitude_m;     // Altitude above sea level in meters
} GeodeticPosition;

// Cartesian position structure (ECEF - Earth Centered Earth Fixed)
typedef struct {
    double x, y, z;       // Position in meters
} CartesianPosition;

// ============================
// Flight State Structure
// ============================

// Complete aircraft flight state
typedef struct {
    GeodeticPosition position;    // Geographic position
    double velocity_body[3];      // Velocity in body frame [forward, right, down]
    double roll_rad;              // Roll angle (radians)
    double pitch_rad;             // Pitch angle (radians)
    double yaw_rad;               // Yaw angle (radians)
} FlightState;

// Convert geodetic to cartesian coordinates (lat/lon/alt to ECEF x/y/z)
void geodetic_to_cartesian(const GeodeticPosition* geod, CartesianPosition* cart);

// Convert cartesian to geodetic coordinates (ECEF x/y/z to lat/lon/alt)
void cartesian_to_geodetic(const CartesianPosition* cart, GeodeticPosition* geod);

// Calculate "up" vector at given geodetic position
void geodetic_up_vector(const GeodeticPosition* geod, double up[3]);

// Calculate "north" vector at given geodetic position
void geodetic_north_vector(const GeodeticPosition* geod, double north[3]);

// Calculate "east" vector at given geodetic position  
void geodetic_east_vector(const GeodeticPosition* geod, double east[3]);

// Create local tangent plane transformation matrix (NED - North East Down)
// Transforms from ECEF to local NED coordinates
void ned_transform_matrix(const GeodeticPosition* geod, double matrix[9]);

// ============================
// Body/Aircraft Coordinate Systems
// ============================

// Transform vector from body frame to earth frame
void body_to_earth(const double body_vector[3], const double euler_angles[3], double earth_vector[3]);

// Transform vector from earth frame to body frame
void earth_to_body(const double earth_vector[3], const double euler_angles[3], double body_vector[3]);

// Transform body velocity to earth velocity using current attitude
void body_to_earth_velocity(const double velocity_body[3], double roll, double pitch, double yaw, double velocity_earth[3]);

// Update position based on earth-frame velocity
void update_position(GeodeticPosition* pos, const double velocity_earth[3], double dt);

// ============================
// Flight Dynamics Utilities
// ============================

// Calculate great circle distance between two geodetic positions (in meters)
double great_circle_distance(const GeodeticPosition* pos1, const GeodeticPosition* pos2);

// Calculate bearing from pos1 to pos2 (in radians, 0 = north)
double calculate_bearing(const GeodeticPosition* pos1, const GeodeticPosition* pos2);

// Calculate angle of attack and sideslip from velocity vector
void calculate_aoa_sideslip(const double velocity_body[3], double* alpha, double* beta);

// Integrate position using velocity (simple Euler integration)
void integrate_position(GeodeticPosition* pos, const double velocity_ned[3], double dt);

// ============================
// Utility Functions
// ============================

// Check if value is NaN (Not a Number)
int is_nan_double(double value);

// Check if 3D vector contains NaN
int vec3_is_nan(const double v[3]);

// Clamp value between min and max
double clamp(double value, double min_val, double max_val);

// Linear interpolation
double lerp(double a, double b, double t);

// Convert degrees to radians
double deg_to_rad(double degrees);

// Convert radians to degrees  
double rad_to_deg(double radians);

// Wrap angle to [-PI, PI] range
double wrap_angle(double angle_rad);

// Print vector for debugging
void vec3_print(const char* label, const double v[3]);

// Print matrix for debugging
void mat3_print(const char* label, const double m[9]);

#ifdef __cplusplus
}
#endif

#endif // VECTOR_MATH_H