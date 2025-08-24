// vector_math.c - Implementation of vector and matrix math library
#include "vector_math.h"
#include <math.h>
#include <stdio.h>

// ============================
// 3D Vector Operations
// ============================

void vec3_add(const double a[3], const double b[3], double result[3]) {
    result[0] = a[0] + b[0];
    result[1] = a[1] + b[1];
    result[2] = a[2] + b[2];
}

void vec3_subtract(const double a[3], const double b[3], double result[3]) {
    result[0] = a[0] - b[0];
    result[1] = a[1] - b[1];
    result[2] = a[2] - b[2];
}

void vec3_scale(const double v[3], double scalar, double result[3]) {
    result[0] = v[0] * scalar;
    result[1] = v[1] * scalar;
    result[2] = v[2] * scalar;
}

double vec3_dot(const double a[3], const double b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

void vec3_cross(const double a[3], const double b[3], double result[3]) {
    result[0] = a[1]*b[2] - a[2]*b[1];
    result[1] = a[2]*b[0] - a[0]*b[2];
    result[2] = a[0]*b[1] - a[1]*b[0];
}

double vec3_magnitude(const double v[3]) {
    return sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

void vec3_normalize(const double v[3], double result[3]) {
    double mag = vec3_magnitude(v);
    if (mag > 1e-12) {
        result[0] = v[0] / mag;
        result[1] = v[1] / mag;
        result[2] = v[2] / mag;
    } else {
        result[0] = result[1] = result[2] = 0.0;
    }
}

void vec3_copy(const double src[3], double dest[3]) {
    dest[0] = src[0];
    dest[1] = src[1];
    dest[2] = src[2];
}

void vec3_set(double v[3], double x, double y, double z) {
    v[0] = x;
    v[1] = y;
    v[2] = z;
}

double vec3_distance(const double a[3], const double b[3]) {
    double diff[3];
    vec3_subtract(a, b, diff);
    return vec3_magnitude(diff);
}

// ============================
// Matrix Operations (3x3)
// ============================

void mat3_identity(double m[9]) {
    m[0] = 1.0; m[1] = 0.0; m[2] = 0.0;
    m[3] = 0.0; m[4] = 1.0; m[5] = 0.0;
    m[6] = 0.0; m[7] = 0.0; m[8] = 1.0;
}

void mat3_copy(const double src[9], double dest[9]) {
    for (int i = 0; i < 9; i++) {
        dest[i] = src[i];
    }
}

void mat3_vec3_mult(const double m[9], const double v[3], double result[3]) {
    result[0] = m[0]*v[0] + m[1]*v[1] + m[2]*v[2];
    result[1] = m[3]*v[0] + m[4]*v[1] + m[5]*v[2];
    result[2] = m[6]*v[0] + m[7]*v[1] + m[8]*v[2];
}

void mat3_mult(const double a[9], const double b[9], double result[9]) {
    result[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    result[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    result[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    
    result[3] = a[3]*b[0] + a[4]*b[3] + a[5]*b[6];
    result[4] = a[3]*b[1] + a[4]*b[4] + a[5]*b[7];
    result[5] = a[3]*b[2] + a[4]*b[5] + a[5]*b[8];
    
    result[6] = a[6]*b[0] + a[7]*b[3] + a[8]*b[6];
    result[7] = a[6]*b[1] + a[7]*b[4] + a[8]*b[7];
    result[8] = a[6]*b[2] + a[7]*b[5] + a[8]*b[8];
}

void mat3_transpose(const double m[9], double result[9]) {
    result[0] = m[0]; result[1] = m[3]; result[2] = m[6];
    result[3] = m[1]; result[4] = m[4]; result[5] = m[7];
    result[6] = m[2]; result[7] = m[5]; result[8] = m[8];
}

void mat3_rotation_x(double angle_rad, double result[9]) {
    double c = cos(angle_rad);
    double s = sin(angle_rad);
    
    result[0] = 1.0; result[1] = 0.0; result[2] = 0.0;
    result[3] = 0.0; result[4] = c;   result[5] = -s;
    result[6] = 0.0; result[7] = s;   result[8] = c;
}

void mat3_rotation_y(double angle_rad, double result[9]) {
    double c = cos(angle_rad);
    double s = sin(angle_rad);
    
    result[0] = c;   result[1] = 0.0; result[2] = s;
    result[3] = 0.0; result[4] = 1.0; result[5] = 0.0;
    result[6] = -s;  result[7] = 0.0; result[8] = c;
}

void mat3_rotation_z(double angle_rad, double result[9]) {
    double c = cos(angle_rad);
    double s = sin(angle_rad);
    
    result[0] = c;   result[1] = -s;  result[2] = 0.0;
    result[3] = s;   result[4] = c;   result[5] = 0.0;
    result[6] = 0.0; result[7] = 0.0; result[8] = 1.0;
}

void mat3_from_euler(double roll, double pitch, double yaw, double result[9]) {
    double cr = cos(roll), sr = sin(roll);
    double cp = cos(pitch), sp = sin(pitch);
    double cy = cos(yaw), sy = sin(yaw);
    
    // Combined rotation matrix: Rz(yaw) * Ry(pitch) * Rx(roll)
    result[0] = cy*cp;
    result[1] = cy*sp*sr - sy*cr;
    result[2] = cy*sp*cr + sy*sr;
    
    result[3] = sy*cp;
    result[4] = sy*sp*sr + cy*cr;
    result[5] = sy*sp*cr - cy*sr;
    
    result[6] = -sp;
    result[7] = cp*sr;
    result[8] = cp*cr;
}

void mat3_to_euler(const double m[9], double* roll, double* pitch, double* yaw) {
    // Extract Euler angles from rotation matrix
    *pitch = asin(-m[6]);
    
    if (cos(*pitch) > 1e-6) {
        *roll = atan2(m[7], m[8]);
        *yaw = atan2(m[3], m[0]);
    } else {
        // Gimbal lock case
        *roll = atan2(-m[5], m[4]);
        *yaw = 0.0;
    }
}

// Convenience functions that use 3x3 arrays instead of flat arrays
void euler_to_rotation_matrix(double roll, double pitch, double yaw, double rotation[3][3]) {
    double flat[9];
    mat3_from_euler(roll, pitch, yaw, flat);
    
    // Convert flat array to 3x3 array
    rotation[0][0] = flat[0]; rotation[0][1] = flat[1]; rotation[0][2] = flat[2];
    rotation[1][0] = flat[3]; rotation[1][1] = flat[4]; rotation[1][2] = flat[5];
    rotation[2][0] = flat[6]; rotation[2][1] = flat[7]; rotation[2][2] = flat[8];
}

void rotation_matrix_to_euler(const double rotation[3][3], double* roll, double* pitch, double* yaw) {
    // Convert 3x3 array to flat array
    double flat[9] = {
        rotation[0][0], rotation[0][1], rotation[0][2],
        rotation[1][0], rotation[1][1], rotation[1][2],
        rotation[2][0], rotation[2][1], rotation[2][2]
    };
    
    mat3_to_euler(flat, roll, pitch, yaw);
}

// ============================
// Geographic Coordinate Systems
// ============================

void geodetic_to_cartesian(const GeodeticPosition* geod, CartesianPosition* cart) {
    double lat = geod->latitude_rad;
    double lon = geod->longitude_rad;
    double alt = geod->altitude_m;
    
    // WGS84 ellipsoid parameters
    double a = 6378137.0;        // Semi-major axis
    double e2 = 0.00669437999014; // First eccentricity squared
    
    double sin_lat = sin(lat);
    double cos_lat = cos(lat);
    double sin_lon = sin(lon);
    double cos_lon = cos(lon);
    
    double N = a / sqrt(1.0 - e2 * sin_lat * sin_lat); // Prime vertical radius
    
    cart->x = (N + alt) * cos_lat * cos_lon;
    cart->y = (N + alt) * cos_lat * sin_lon;
    cart->z = (N * (1.0 - e2) + alt) * sin_lat;
}

void cartesian_to_geodetic(const CartesianPosition* cart, GeodeticPosition* geod) {
    double x = cart->x;
    double y = cart->y;
    double z = cart->z;
    
    // WGS84 ellipsoid parameters
    double a = 6378137.0;
    double e2 = 0.00669437999014;
    double b = a * sqrt(1.0 - e2);
    
    double p = sqrt(x*x + y*y);
    double theta = atan2(z*a, p*b);
    
    // Iterative solution for latitude
    double sin_theta = sin(theta);
    double cos_theta = cos(theta);
    
    geod->longitude_rad = atan2(y, x);
    geod->latitude_rad = atan2(z + e2*b*sin_theta*sin_theta*sin_theta, 
                               p - e2*a*cos_theta*cos_theta*cos_theta);
    
    double sin_lat = sin(geod->latitude_rad);
    double N = a / sqrt(1.0 - e2 * sin_lat * sin_lat);
    geod->altitude_m = p / cos(geod->latitude_rad) - N;
}

void geodetic_up_vector(const GeodeticPosition* geod, double up[3]) {
    double lat = geod->latitude_rad;
    double lon = geod->longitude_rad;
    
    up[0] = cos(lat) * cos(lon);
    up[1] = cos(lat) * sin(lon);
    up[2] = sin(lat);
}

void geodetic_north_vector(const GeodeticPosition* geod, double north[3]) {
    double lat = geod->latitude_rad;
    double lon = geod->longitude_rad;
    
    north[0] = -sin(lat) * cos(lon);
    north[1] = -sin(lat) * sin(lon);
    north[2] = cos(lat);
}

void geodetic_east_vector(const GeodeticPosition* geod, double east[3]) {
    double lon = geod->longitude_rad;
    
    east[0] = -sin(lon);
    east[1] = cos(lon);
    east[2] = 0.0;
}

void ned_transform_matrix(const GeodeticPosition* geod, double matrix[9]) {
    double north[3], east[3], down[3];
    
    geodetic_north_vector(geod, north);
    geodetic_east_vector(geod, east);
    geodetic_up_vector(geod, down);
    
    // Down is negative up
    vec3_scale(down, -1.0, down);
    
    // Build transformation matrix (rows are NED basis vectors)
    matrix[0] = north[0]; matrix[1] = north[1]; matrix[2] = north[2];
    matrix[3] = east[0];  matrix[4] = east[1];  matrix[5] = east[2];
    matrix[6] = down[0];  matrix[7] = down[1];  matrix[8] = down[2];
}

// ============================
// Body/Aircraft Coordinate Systems
// ============================

void body_to_earth(const double body_vector[3], const double euler_angles[3], double earth_vector[3]) {
    double roll = euler_angles[0];
    double pitch = euler_angles[1];
    double yaw = euler_angles[2];
    
    double rotation_matrix[9];
    mat3_from_euler(roll, pitch, yaw, rotation_matrix);
    mat3_vec3_mult(rotation_matrix, body_vector, earth_vector);
}

void earth_to_body(const double earth_vector[3], const double euler_angles[3], double body_vector[3]) {
    double roll = euler_angles[0];
    double pitch = euler_angles[1];
    double yaw = euler_angles[2];
    
    double rotation_matrix[9], transpose[9];
    mat3_from_euler(roll, pitch, yaw, rotation_matrix);
    mat3_transpose(rotation_matrix, transpose);
    mat3_vec3_mult(transpose, earth_vector, body_vector);
}

void body_to_earth_velocity(const double velocity_body[3], double roll, double pitch, double yaw, double velocity_earth[3]) {
    double euler_angles[3] = {roll, pitch, yaw};
    body_to_earth(velocity_body, euler_angles, velocity_earth);
}

void update_position(GeodeticPosition* pos, const double velocity_earth[3], double dt) {
    // Simple integration: position += velocity * dt
    // Note: This is approximate and doesn't account for Earth curvature properly
    
    // Convert earth velocity to lat/lon changes
    double lat_change = velocity_earth[0] / EARTH_RADIUS_M;
    double lon_change = velocity_earth[1] / (EARTH_RADIUS_M * cos(pos->latitude_rad));
    double alt_change = velocity_earth[2];
    
    pos->latitude_rad += lat_change * dt;
    pos->longitude_rad += lon_change * dt;
    pos->altitude_m += alt_change * dt;
}

// ============================
// Flight Dynamics Utilities
// ============================

double great_circle_distance(const GeodeticPosition* pos1, const GeodeticPosition* pos2) {
    double lat1 = pos1->latitude_rad;
    double lat2 = pos2->latitude_rad;
    double dlon = pos2->longitude_rad - pos1->longitude_rad;
    
    double a = sin((lat2-lat1)/2) * sin((lat2-lat1)/2) + 
               cos(lat1) * cos(lat2) * sin(dlon/2) * sin(dlon/2);
    double c = 2 * atan2(sqrt(a), sqrt(1-a));
    
    return EARTH_RADIUS_M * c;
}

double calculate_bearing(const GeodeticPosition* pos1, const GeodeticPosition* pos2) {
    double lat1 = pos1->latitude_rad;
    double lat2 = pos2->latitude_rad;
    double dlon = pos2->longitude_rad - pos1->longitude_rad;
    
    double y = sin(dlon) * cos(lat2);
    double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dlon);
    
    return atan2(y, x);
}

void calculate_aoa_sideslip(const double velocity_body[3], double* alpha, double* beta) {
    double u = velocity_body[0]; // Forward velocity
    double v = velocity_body[1]; // Side velocity  
    double w = velocity_body[2]; // Up velocity
    
    double airspeed = vec3_magnitude(velocity_body);
    
    if (airspeed > 1e-6) {
        *alpha = atan2(w, u);  // Angle of attack
        *beta = asin(v / airspeed);  // Sideslip angle
    } else {
        *alpha = 0.0;
        *beta = 0.0;
    }
}

void integrate_position(GeodeticPosition* pos, const double velocity_ned[3], double dt) {
    update_position(pos, velocity_ned, dt);
}

// ============================
// Utility Functions
// ============================

int is_nan_double(double value) {
    return value != value; // NaN is the only value that doesn't equal itself
}

int vec3_is_nan(const double v[3]) {
    return is_nan_double(v[0]) || is_nan_double(v[1]) || is_nan_double(v[2]);
}

double clamp(double value, double min_val, double max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

double lerp(double a, double b, double t) {
    return a + t * (b - a);
}

double deg_to_rad(double degrees) {
    return degrees * DEG_TO_RAD;
}

double rad_to_deg(double radians) {
    return radians * RAD_TO_DEG;
}

double wrap_angle(double angle_rad) {
    while (angle_rad > PI) angle_rad -= TWO_PI;
    while (angle_rad < -PI) angle_rad += TWO_PI;
    return angle_rad;
}

void vec3_print(const char* label, const double v[3]) {
    printf("%s: [%.3f, %.3f, %.3f]\n", label, v[0], v[1], v[2]);
}

void mat3_print(const char* label, const double m[9]) {
    printf("%s:\n", label);
    printf("  [%.3f  %.3f  %.3f]\n", m[0], m[1], m[2]);
    printf("  [%.3f  %.3f  %.3f]\n", m[3], m[4], m[5]);
    printf("  [%.3f  %.3f  %.3f]\n", m[6], m[7], m[8]);
}