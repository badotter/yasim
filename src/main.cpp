// main.cpp - FlightGear WASM implementation with real flight state
#include <emscripten/emscripten.h>
#include <cmath>
#include <cstdio>
#include <string>
#include <sstream>

#include "tinyxml2.h"
using namespace tinyxml2;

// Include FlightGear-compatible libraries
extern "C" {
#include "ls_matrix.h"
#include "vector_math.h"
#include "flightgear_state.h"
}
#include "wasm_stubs.hpp"
#include "wasm_property_system.hpp"

#include "yasim-common.hpp"
#include "Math.hpp"
#include "Vector.hpp"
#include "Version.hpp"

//#include "SGAtomic.hxx"

#include "RigidBody.hpp"
#include "Atmosphere.hpp"
#include "Surface.hpp"
#include "Wing.hpp"
#include "Jet.hpp"

#include "Turbulence.hpp"
#include "Glue.hpp"
#include "Ground.hpp"
#include "Gear.hpp"

#include "Propeller.hpp"
#include "PropEngine.hpp"
#include "PistonEngine.hpp"
#include "TurbineEngine.hpp"
#include "ElectricEngine.hpp"
#include "SimpleJet.hpp"

#include "Hook.hpp"
#include "Launchbar.hpp"
#include "Rotor.hpp"
#include "Rotorpart.hpp"

#include "ControlMap.hpp"
#include "Model.hpp"
#include "Airplane.hpp"
#include "FGFDM.hpp"
#include "FGGround.hpp"


// Global flight state for persistent simulation
static FlightGearState g_flight_state;
static int g_state_initialized = 0;
static yasim::Version g_version;
static yasim::FGFDM* g_fdm = nullptr;
static bool g_yasim_initialized = false;

// Simple XML attribute parser for WASM
class SimpleXMLAttributes : public XMLAttributes {
private:
    std::map<std::string, std::string> _attrs;
    
public:
    void addAttribute(const std::string& name, const std::string& value) {
        _attrs[name] = value;
    }
    
    virtual int size() const override { return _attrs.size(); }
    virtual bool hasAttribute(const char* name) const override {
        return _attrs.find(name) != _attrs.end();
    }
    virtual const char* getValue(const char* name) const override {
        auto it = _attrs.find(name);
        return (it != _attrs.end()) ? it->second.c_str() : nullptr;
    }
    virtual const char* getValue(int i) const override { return nullptr; } // Not implemented
    virtual const char* getName(int i) const override { return nullptr; }  // Not implemented
};

void debugPrintXML(XMLElement* elem, int depth = 0) {
    printf("Debug print xml???\n");
    if (!elem) return;
    printf("Got an elem... %s \n", elem->Name());

    // Indentation for readability
    for (int i = 0; i < depth; i++) printf("  ");

    // Print element name
    printf("<%s", elem->Name());

    // Print attributes
    for (const XMLAttribute* attr = elem->FirstAttribute(); attr; attr = attr->Next()) {
        printf(" %s=\"%s\"", attr->Name(), attr->Value());
    }

    printf(">");

    // If it has text, print it
    if (elem->GetText()) {
        printf("%s", elem->GetText());
    }

    printf("\n");

    // Recurse into children
    for (XMLElement* child = elem->FirstChildElement(); child; child = child->NextSiblingElement()) {
        debugPrintXML(child, depth + 1);
    }

    // Closing tag
    for (int i = 0; i < depth; i++) printf("  ");
    printf("</%s>\n", elem->Name());
}

//XML parser using TinyXML2
void parseXMLContent(const std::string& xml, yasim::FGFDM* fdm) {
    if (!fdm->doc) {
        fdm->doc = new tinyxml2::XMLDocument();
    } else {
        fdm->doc->Clear(); // clear any previous XML
    }

    // Parse directly into FGFDM's doc
    tinyxml2::XMLError err = fdm->doc->Parse(xml.c_str());
    if (err != XML_SUCCESS) {
        printf("TinyXML2 parse error: %s\n", fdm->doc->ErrorStr());
        throw std::runtime_error("XML parsing failed");
    }
    fdm->root = fdm->doc->RootElement();

    // Recursive lambda to walk nodes
    std::function<void(XMLElement*)> traverse =
        [&](XMLElement* elem) {
            if (!elem) return;

            // Collect attributes
            SimpleXMLAttributes attrs;
            for (const XMLAttribute* attr = elem->FirstAttribute(); attr; attr = attr->Next()) {
                attrs.addAttribute(attr->Name(), attr->Value());
            }

            // Notify FDM of start element
            fdm->startElement(elem->Name(), attrs);
            printf("Started element: %s\n", elem->Name());

            // Recurse into children
            for (XMLElement* child = elem->FirstChildElement(); child; child = child->NextSiblingElement()) {
                traverse(child);
            }

            // Notify FDM of end element
            fdm->endElement(elem->Name());
        };

    // Start at root
    XMLElement* root = fdm->doc->RootElement();
    if (!root) {
        throw std::runtime_error("XML has no root element");
    }

    traverse(root);
}

// Simple XML parser - fuck this noise
/*
void parseXMLContent(const std::string& xml, yasim::FGFDM* fdm) {
    std::istringstream stream(xml);
    std::string line;
    
    while (std::getline(stream, line)) {
        // Skip comments and empty lines
        if (line.find("<!--") != std::string::npos || line.empty()) continue;
        
        // Look for opening tags
        size_t start = line.find('<');
        size_t end = line.find('>');
        
        if (start != std::string::npos && end != std::string::npos && start < end) {
            std::string tag_content = line.substr(start + 1, end - start - 1);
            
            // Skip closing tags
            if (tag_content[0] == '/') continue;
            
            // Parse tag name and attributes
            std::istringstream tag_stream(tag_content);
            std::string tag_name;
            tag_stream >> tag_name;
            
            SimpleXMLAttributes attrs;
            std::string attr_pair;
            while (tag_stream >> attr_pair) {
                size_t eq_pos = attr_pair.find('=');
                if (eq_pos != std::string::npos) {
                    std::string name = attr_pair.substr(0, eq_pos);
                    std::string value = attr_pair.substr(eq_pos + 1);
                    
                    // Remove quotes
                    if (value.front() == '"' && value.back() == '"') {
                        value = value.substr(1, value.length() - 2);
                    }
                    
                    attrs.addAttribute(name, value);
                }
            }
            
            printf("Parsing XML element: %s\n", tag_name.c_str());
            fdm->startElement(tag_name.c_str(), attrs);
        }
    }
}*/

// Wrap all WASM exports in extern "C" to prevent name mangling
extern "C" {

EMSCRIPTEN_KEEPALIVE
void readXML(const char* filename, yasim::FGFDM& fdm) {
    // Read XML file (from browser File API or embedded string)
    //std::string xmlContent = loadXMLFile(filename);
    //SimpleXMLParser parser(xmlContent);
    //parser.parse(fdm);  // Calls startElement/endElement
    printf("Parsing XML content (simplified)\n");
}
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
double test_yasim_core() {
    printf("Testing YASim core components...\n");
    
    // Test YASim constants (note the yasim:: namespace)
    printf("YASim PI: %.6f\n", yasim::YASIM_PI);
    printf("DEG2RAD: %.6f, RAD2DEG: %.6f\n", yasim::DEG2RAD, yasim::RAD2DEG);
    printf("FT2M: %.4f, KTS2MPS: %.6f\n", yasim::FT2M, yasim::KTS2MPS);
    
    // Test YASim Math functions (note the yasim:: namespace)
    float test_vec1[3] = {1.0f, 2.0f, 3.0f};
    float test_vec2[3] = {4.0f, 5.0f, 6.0f};
    float result_vec[3];
    
    yasim::Math::add3(test_vec1, test_vec2, result_vec);
    printf("Vec add: [%.1f, %.1f, %.1f]\n", result_vec[0], result_vec[1], result_vec[2]);
    
    yasim::Math::cross3(test_vec1, test_vec2, result_vec);
    printf("Vec cross: [%.1f, %.1f, %.1f]\n", result_vec[0], result_vec[1], result_vec[2]);
    
    float magnitude = yasim::Math::mag3(test_vec1);
    printf("Vec magnitude: %.3f\n", magnitude);
    
    // Test YASim Vector container (note the yasim:: namespace)
    yasim::Vector test_container;
    test_container.add((void*)0x1000);  // Dummy pointers for testing
    test_container.add((void*)0x2000);
    test_container.add((void*)0x3000);
    
    printf("Vector size: %d\n", test_container.size());
    printf("Vector empty: %s\n", test_container.empty() ? "true" : "false");
    
    // Test matrix operations
    float identity[9];
    yasim::Math::identity33(identity);
    printf("Identity matrix: [%.0f %.0f %.0f] [%.0f %.0f %.0f] [%.0f %.0f %.0f]\n",
           identity[0], identity[1], identity[2],
           identity[3], identity[4], identity[5], 
           identity[6], identity[7], identity[8]);
    
    // Test Euler angle conversion
    float roll = yasim::DEG2RAD * 10.0f;
    float pitch = yasim::DEG2RAD * 5.0f; 
    float yaw = yasim::DEG2RAD * 15.0f;
    
    float rotation_matrix[9];
    yasim::Math::euler2matrix(roll, pitch, yaw, rotation_matrix);
    
    float roll2, pitch2, yaw2;
    yasim::Math::matrix2euler(rotation_matrix, &roll2, &pitch2, &yaw2);
    
    printf("Euler test: Input (%.1f°, %.1f°, %.1f°) -> Output (%.1f°, %.1f°, %.1f°)\n",
           roll * yasim::RAD2DEG, pitch * yasim::RAD2DEG, yaw * yasim::RAD2DEG,
           roll2 * yasim::RAD2DEG, pitch2 * yasim::RAD2DEG, yaw2 * yasim::RAD2DEG);
    
    printf("YASim core test complete!\n");
    return magnitude; // Return something for verification
}

EMSCRIPTEN_KEEPALIVE
double test_comprehensive_flight () {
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


EMSCRIPTEN_KEEPALIVE
int test_rigidbody_basic() {
    printf("=== RigidBody Basic Test ===\n");
    
    yasim::RigidBody body;
    
    // Add some masses
    float pos1[3] = {1.0f, 0.0f, 0.0f};  // 1m forward
    float pos2[3] = {0.0f, 1.0f, 0.0f};  // 1m right
    float pos3[3] = {0.0f, 0.0f, 1.0f};  // 1m up
    
    int mass1 = body.addMass(100.0f, pos1, true);   // 100kg static mass
    int mass2 = body.addMass(50.0f, pos2, false);   // 50kg dynamic mass
    int mass3 = body.addMass(75.0f, pos3, true);    // 75kg static mass
    
    printf("Added masses: %d, %d, %d\n", mass1, mass2, mass3);
    
    // Recalculate mass properties
    body.recalc();
    
    float totalMass = body.getTotalMass();
    float cg[3];
    body.getCG(cg);
    
    printf("Total mass: %.2f kg\n", totalMass);
    printf("Center of gravity: (%.3f, %.3f, %.3f)\n", cg[0], cg[1], cg[2]);
    
    // Apply a force and check acceleration
    float force[3] = {1000.0f, 0.0f, 0.0f};  // 1000N forward
    body.reset();
    body.addForce(force);
    
    float accel[3];
    body.getAccel(accel);
    printf("Acceleration from 1000N forward force: (%.3f, %.3f, %.3f) m/s²\n", 
           accel[0], accel[1], accel[2]);
    
    // Expected: F=ma, so a = F/m = 1000/225 ≈ 4.44 m/s²
    float expected_accel = 1000.0f / totalMass;
    float error = yasim::Math::abs(accel[0] - expected_accel);
    
    printf("Expected forward acceleration: %.3f m/s², Error: %.6f\n", expected_accel, error);
    
    return (error < 0.001f) ? 1 : 0;  // Pass if error < 1mm/s²
}

EMSCRIPTEN_KEEPALIVE
int test_rigidbody_torque() {
    printf("=== RigidBody Torque Test ===\n");
    
    yasim::RigidBody body;
    
    // Add masses to create an interesting inertia tensor
    float pos1[3] = {2.0f, 0.0f, 0.0f};  // Mass at tip of 2m lever arm
    float pos2[3] = {0.0f, 0.0f, 0.0f};  // Mass at center for stability
    body.addMass(100.0f, pos1, true);
    body.addMass(10.0f, pos2, true);   // Small mass at center
    body.recalc();
    
    float cg[3];
    body.getCG(cg);
    printf("Center of gravity: (%.3f, %.3f, %.3f)\n", cg[0], cg[1], cg[2]);
    
    // Apply force at the mass location (should create torque)
    float force[3] = {0.0f, 0.0f, 1000.0f};  // 1000N upward force
    body.reset();
    body.addForce(pos1, force);  // Force applied at mass position
    
    float angAccel[3];
    body.getAngularAccel(angAccel);
    
    printf("Angular acceleration from offset force: (%.6f, %.6f, %.6f) rad/s²\n", 
           angAccel[0], angAccel[1], angAccel[2]);
    
    // Calculate expected torque: r_rel × F where r_rel is position relative to CG
    float r_rel[3] = {pos1[0] - cg[0], pos1[1] - cg[1], pos1[2] - cg[2]};
    float torque[3];
    yasim::Math::cross3(r_rel, force, torque);
    printf("Position relative to CG: (%.3f, %.3f, %.3f)\n", r_rel[0], r_rel[1], r_rel[2]);
    printf("Expected torque vector: (%.1f, %.1f, %.1f) N⋅m\n", torque[0], torque[1], torque[2]);
    
    // The torque should be about Y-axis: T = r × F = (r_x, 0, 0) × (0, 0, F_z) = (0, -r_x*F_z, 0)
    float expected_torque_y = -r_rel[0] * force[2];
    printf("Expected Y-axis torque: %.1f N⋅m\n", expected_torque_y);
    
    // Check if we got significant angular acceleration about Y-axis
    float ang_accel_mag = yasim::Math::mag3(angAccel);
    printf("Total angular acceleration magnitude: %.6f rad/s²\n", ang_accel_mag);
    
    // Test passes if we get any measurable angular acceleration
    return (ang_accel_mag > 1e-6f) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
int test_atmosphere_standard() {
    printf("=== Atmosphere Standard Test ===\n");
    
    yasim::Atmosphere atmo;
    
    // Test sea level standard conditions
    atmo.setStandard(0.0f);
    float temp_sl = atmo.getTemperature();
    float press_sl = atmo.getPressure();
    float dens_sl = atmo.getDensity();
    
    printf("Sea level conditions:\n");
    printf("  Temperature: %.2f K (%.2f°C)\n", temp_sl, temp_sl - 273.15f);
    printf("  Pressure: %.1f Pa (%.2f kPa)\n", press_sl, press_sl / 1000.0f);
    printf("  Density: %.5f kg/m³\n", dens_sl);
    
    // Test at 10,000 feet (≈3048m)
    atmo.setStandard(3048.0f);
    float temp_10k = atmo.getTemperature();
    float press_10k = atmo.getPressure();
    float dens_10k = atmo.getDensity();
    
    printf("10,000 ft (3048m) conditions:\n");
    printf("  Temperature: %.2f K (%.2f°C)\n", temp_10k, temp_10k - 273.15f);
    printf("  Pressure: %.1f Pa (%.2f kPa)\n", press_10k, press_10k / 1000.0f);
    printf("  Density: %.5f kg/m³\n", dens_10k);
    
    // Verify that values decrease with altitude
    int temp_ok = (temp_10k < temp_sl);
    int press_ok = (press_10k < press_sl);
    int dens_ok = (dens_10k < dens_sl);
    
    printf("Altitude variation check: temp %s, pressure %s, density %s\n",
           temp_ok ? "OK" : "FAIL",
           press_ok ? "OK" : "FAIL", 
           dens_ok ? "OK" : "FAIL");
    
    return (temp_ok && press_ok && dens_ok) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
int test_atmosphere_mach_speed() {
    printf("=== Atmosphere Mach/Speed Test ===\n");
    
    yasim::Atmosphere atmo;
    atmo.setStandard(0.0f);  // Sea level
    
    // Test Mach number calculations
    float mach_1 = 1.0f;
    float speed_of_sound = atmo.speedFromMach(mach_1);
    float mach_back = atmo.machFromSpeed(speed_of_sound);
    
    printf("Speed of sound at sea level: %.1f m/s (%.1f mph)\n", 
           speed_of_sound, speed_of_sound * 2.237f);
    printf("Mach 1.0 → %.1f m/s → Mach %.3f (roundtrip test)\n", 
           speed_of_sound, mach_back);
    
    // Test at altitude
    atmo.setStandard(11000.0f);  // ~36,000 ft
    float speed_alt = atmo.speedFromMach(1.0f);
    printf("Speed of sound at 11km altitude: %.1f m/s\n", speed_alt);
    
    // Sound speed should be lower at altitude (colder air)
    int altitude_ok = (speed_alt < speed_of_sound);
    int roundtrip_ok = (yasim::Math::abs(mach_back - 1.0f) < 0.001f);
    
    printf("Altitude effect: %s, Roundtrip accuracy: %s\n",
           altitude_ok ? "OK" : "FAIL",
           roundtrip_ok ? "OK" : "FAIL");
    
    return (altitude_ok && roundtrip_ok) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
void test_phase_two_comprehensive() {
    printf("=== Phase Two Comprehensive Test ===\n");
    printf("Testing RigidBody, Integrator, and Atmosphere components...\n\n");
    
    int rigidbody_basic = test_rigidbody_basic();
    printf("\n");
    
    int rigidbody_torque = test_rigidbody_torque();
    printf("\n");
    
    int atmosphere_std = test_atmosphere_standard();
    printf("\n");
    
    int atmosphere_mach = test_atmosphere_mach_speed();
    printf("\n");
    
    int total_tests = 4;
    int passed_tests = rigidbody_basic + rigidbody_torque + atmosphere_std + atmosphere_mach;
    
    printf("=== Phase Two Test Summary ===\n");
    printf("RigidBody Basic: %s\n", rigidbody_basic ? "PASS" : "FAIL");
    printf("RigidBody Torque: %s\n", rigidbody_torque ? "PASS" : "FAIL");
    printf("Atmosphere Standard: %s\n", atmosphere_std ? "PASS" : "FAIL");
    printf("Atmosphere Mach/Speed: %s\n", atmosphere_mach ? "PASS" : "FAIL");
    printf("\nOverall: %d/%d tests passed\n", passed_tests, total_tests);
    
    if (passed_tests == total_tests) {
        printf("🎉 All Phase Two components working correctly!\n");
    } else {
        printf("❌ Some Phase Two components need attention\n");
    }
}


EMSCRIPTEN_KEEPALIVE
int test_surface_basic() {
    printf("=== Surface Basic Test ===\n");
    
    yasim::Version version;
    float pos[3] = {0.0f, 0.0f, 0.0f};
    yasim::Surface surface(&version, pos, 1.0f);
    
    // Set up a basic wing surface
    surface.setChord(2.0f);  // 2m chord
    surface.setLiftCoefficient(0.1f);  // Cl = 0.1 per unit AoA
    surface.setDragCoefficient(0.01f); // Cd = 0.01
    surface.setStall(0, 15.0f * 3.14159f/180.0f); // 15° stall angle
    surface.setStallPeak(0, 1.2f);  // Peak lift coefficient
    
    // Test airflow at different angles of attack
    yasim::Atmosphere atmo;
    atmo.setStandard(0.0f);
    float rho = atmo.getDensity();
    float mach = 0.1f;  // Low speed
    
    float wind[3], force[3], torque[3];
    float speed = 50.0f; // 50 m/s airspeed
    
    // Test at 5° angle of attack
    float aoa = 5.0f * 3.14159f/180.0f;
    wind[0] = -speed * yasim::Math::cos(aoa);  // -X (headwind)
    wind[1] = 0.0f;                            // No crosswind
    wind[2] = speed * yasim::Math::sin(aoa);   // +Z (upward component)
    
    surface.calcForce(wind, rho, mach, force, torque);
    
    printf("Test conditions: %.1f m/s at %.1f° AoA\n", speed, aoa*180.0f/3.14159f);
    return 1;
}


EMSCRIPTEN_KEEPALIVE
void test_rotor_system() {
    printf("=== Testing Rotor System ===\n");
    yasim::Rotor rotor;

    //rotor.setRotorSpeed(300.0f);
    //rotor.setBladePitch(5.0f);
    //rotor.setCollective(10.0f);
    //rotor.update(0.016f);  // Simulate 16 ms timestep

    printf("Rotor system test completed!\n");
}

///////////////////////////////////////////////////////////////////////////////////////////////
/////////////////// YASIM / FGFDM  ////////////////////////////////////////////////////////////

EMSCRIPTEN_KEEPALIVE
int yasim_test_minimal() {
    printf("=== YASim Minimal Test ===\n");
    
    // Test just creating the FGFDM object
    yasim::FGFDM* fdm = new yasim::FGFDM();
    if (!fdm) {
        printf("Failed to create FGFDM\n");
        return 0;
    }
    
    printf("FGFDM created successfully!\n");
    
    // Get the airplane object
    yasim::Airplane* airplane = fdm->getAirplane();
    if (!airplane) {
        printf("No airplane object available\n");
        delete fdm;
        return 0;
    }
    
    printf("Airplane object retrieved\n");
    
    // Test basic airplane properties
    airplane->setEmptyWeight(1320.0f * yasim::LBS2KG); // 1320 lbs
    printf("Empty weight set: %.2f kg\n", airplane->getEmptyWeight());
    
    // Clean up
    delete fdm;
    printf("YASim minimal test completed successfully!\n");
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int yasim_init() {
    printf("=== Initializing YASim FDM ===\n");
    
    if (g_fdm) {
        delete g_fdm;
    }
    
    g_fdm = new yasim::FGFDM();
    g_yasim_initialized = false;
    
    printf("YASim FDM created successfully\n");
    return 1;
}

EMSCRIPTEN_KEEPALIVE
void yasim_cleanup() {
    if (g_fdm) {
        delete g_fdm;
        g_fdm = nullptr;
    }
    g_yasim_initialized = false;
    printf("YASim FDM cleaned up\n");
}

EMSCRIPTEN_KEEPALIVE
int yasim_load_simple_aircraft() {
    if (!g_fdm) {
        printf("Error: YASim FDM not initialized. Call yasim_init() first.\n");
        return 0;
    }
    
    printf("=== Creating Complete Test Aircraft ===\n");
    
    try {
        yasim::Airplane* airplane = g_fdm->getAirplane();
        
        // Set basic aircraft properties - realistic light aircraft
        airplane->setEmptyWeight(600.0f); // 600 kg (about 1320 lbs)
        airplane->setVersion("YASIM_VERSION_CURRENT");
        
        printf("Empty weight set: %.2f kg\n", airplane->getEmptyWeight());
        
        // Create approach configuration (MUST be defined before cruise)
        airplane->setConfig(yasim::Airplane::Configuration::APPROACH, 
                           30.0f,    // 30 m/s approach speed (about 60 knots)
                           0.0f,     // sea level
                           0.2f,     // 20% fuel
                           0.0f,     // no glide angle
                           8.0f * yasim::DEG2RAD);   // 8 degree AoA
        
        printf("Approach configuration set\n");
        
        // Create cruise configuration  
        airplane->setConfig(yasim::Airplane::Configuration::CRUISE,
                           70.0f,    // 70 m/s cruise speed (about 140 knots)
                           1500.0f,  // 1500m altitude
                           0.5f,     // 50% fuel
                           0.0f);    // no glide angle
        
        printf("Cruise configuration set\n");
        
        // Add main wing - this is critical for YASim to work!
        yasim::Wing* wing = airplane->getWing();
        
        float base[3] = {0.0f, 0.0f, 0.0f};    // Wing root at aircraft center
        float chord = 1.5f;                     // 1.5m root chord
        float length = 4.0f;                    // 4m half-span (8m total wingspan)
        float taper = 0.6f;                     // Taper to 60% at tip
        float sweep = 0.0f;                     // No sweep
        float dihedral = 2.0f * yasim::DEG2RAD; // 2 degrees dihedral
        float twist = -2.0f * yasim::DEG2RAD;   // 2 degrees washout
        float camber = 0.05f;                   // 5% camber
        float idrag = 1.0f;                     // Induced drag factor
        float incidence = 1.0f * yasim::DEG2RAD; // 1 degree incidence
        
        int wingSection = wing->addWingSection(base, chord, length, taper, sweep, 
                                              dihedral, twist, camber, idrag, incidence);
        printf("Main wing section added: %d\n", wingSection);
        
        // Add horizontal stabilizer (tail) - YASim needs this for stability
        yasim::Wing* hstab = airplane->getTail();
        
        float tail_base[3] = {-4.0f, 0.0f, 0.2f}; // 4m behind wing, slightly up
        float tail_chord = 0.8f;                   // Smaller chord
        float tail_span = 1.5f;                    // Smaller span
        float tail_taper = 0.8f;
        
        int tailSection = hstab->addWingSection(tail_base, tail_chord, tail_span, tail_taper, 
                                               0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
        printf("Horizontal stabilizer added: %d\n", tailSection);
        
        // Add vertical stabilizer - also important for stability
        yasim::Wing* vstab = new yasim::Wing(airplane, false); // false = no mirror (single fin)
        
        float fin_base[3] = {-4.0f, 0.0f, 0.0f};  // At tail
        float fin_chord = 1.0f;
        float fin_height = 1.2f;                   // Height of fin
        
        int finSection = vstab->addWingSection(fin_base, fin_chord, fin_height, 0.7f,
                                              0.0f, 90.0f * yasim::DEG2RAD, // 90 degrees dihedral = vertical
                                              0.0f, 0.0f, 1.0f, 0.0f);
        airplane->addVStab(vstab);
        printf("Vertical stabilizer added: %d\n", finSection);
        
        // Add a simple fuselage for drag
        float fuse_a[3] = {2.0f, 0.0f, 0.0f};   // Nose
        float fuse_b[3] = {-4.0f, 0.0f, 0.0f};  // Tail
        airplane->addFuselage(fuse_a, fuse_b, 1.2f, 0.3f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f);
        printf("Fuselage added\n");
        
        // Add landing gear for ground contact
        float gear_pos[3] = {0.5f, 0.0f, -1.0f}; // Main gear
        yasim::Gear* gear = new yasim::Gear();
        gear->setPosition(gear_pos);
        float gear_compression[3] = {0.0f, 0.0f, 0.2f};
        gear->setCompression(gear_compression);
        airplane->addGear(gear);
        printf("Landing gear added\n");
        
        // Add a fuel tank
        float tank_pos[3] = {0.0f, 0.0f, 0.0f};
        airplane->addTank(tank_pos, 100.0f, 0.8f); // 100kg fuel capacity
        printf("Fuel tank added\n");
        
        // Compile the aircraft (solve the flight model)
        printf("Compiling aircraft model...\n");
        airplane->compile();
        printf("Aircraft compilation complete!\n");
        
        // Check if compilation was successful
        const char* failMsg = airplane->getFailureMsg();
        if (failMsg) {
            printf("Aircraft compilation failed: %s\n", failMsg);
            return 0;
        }
        
        printf("Solution iterations: %d\n", airplane->getSolutionIterations());
        printf("Drag coefficient: %.6f\n", airplane->getDragCoefficient());
        printf("Cruise AoA: %.2f degrees\n", airplane->getCruiseAoA() * yasim::RAD2DEG);
        
        // Initialize the FDM
        printf("Initializing FDM...\n");
        g_fdm->init();
        g_yasim_initialized = true;
        
        // Check the initial state
        yasim::State* state = airplane->getModel()->getState();
        if (state) {
            printf("Initial state: pos=[%f, %f, %f], v=[%f, %f, %f]\n",
                   state->pos[0], state->pos[1], state->pos[2],
                   state->v[0], state->v[1], state->v[2]);
        }
        
        printf("YASim FDM initialized successfully!\n");
        return 1;
        
    } catch (const std::exception& e) {
        printf("Error loading YASim aircraft: %s\n", e.what());
        return 0;
    } catch (...) {
        printf("Unknown error loading YASim aircraft\n");
        return 0;
    }
}

EMSCRIPTEN_KEEPALIVE
double yasim_step(double dt) {
    if (!g_fdm || !g_yasim_initialized) {
        printf("YASim not initialized\n");
        return -1.0;
    }
    
    // Add input validation
    if (std::isnan(dt) || dt <= 0.0 || dt > 1.0) {
        printf("ERROR: Invalid dt parameter: %f\n", dt);
        return -1.0;
    }
    
    try {
        printf("yasim_step: dt=%f\n", dt);
        
        // Run one simulation step
        g_fdm->iterate((float)dt);
        
        // Return current altitude for verification
        yasim::Airplane* airplane = g_fdm->getAirplane();
        if (airplane && airplane->getModel()) {
            yasim::State* state = airplane->getModel()->getState();
            if (state) {
                float altitude = state->pos[2];
                printf("yasim_step: state->pos = [%f, %f, %f]\n", 
                       state->pos[0], state->pos[1], state->pos[2]);
                
                // Check for NaN
                if (std::isnan(altitude)) {
                    printf("ERROR: Altitude is NaN! State position: [%f, %f, %f]\n",
                           state->pos[0], state->pos[1], state->pos[2]);
                    return -999.0; // Return a recognizable error value
                }
                
                return altitude;
            } else {
                printf("ERROR: No state object available\n");
                return -2.0;
            }
        } else {
            printf("ERROR: No airplane or model available\n");
            return -3.0;
        }
        
    } catch (const std::exception& e) {
        printf("Error in YASim step: %s\n", e.what());
        return -1.0;
    }
}

EMSCRIPTEN_KEEPALIVE
double yasim_get_drag_coefficient() {
    if (!g_fdm || !g_yasim_initialized) {
        return -1.0;
    }
    
    yasim::Airplane* airplane = g_fdm->getAirplane();
    return airplane ? airplane->getDragCoefficient() : -1.0;
}

EMSCRIPTEN_KEEPALIVE
double yasim_get_cruise_aoa() {
    if (!g_fdm || !g_yasim_initialized) {
        return -1.0;
    }
    
    yasim::Airplane* airplane = g_fdm->getAirplane();
    return airplane ? airplane->getCruiseAoA() * yasim::RAD2DEG : -1.0;
}

EMSCRIPTEN_KEEPALIVE
int yasim_get_solution_iterations() {
    if (!g_fdm || !g_yasim_initialized) {
        return -1;
    }
    
    yasim::Airplane* airplane = g_fdm->getAirplane();
    return airplane ? airplane->getSolutionIterations() : -1;
}

EMSCRIPTEN_KEEPALIVE
const char* yasim_get_failure_message() {
    if (!g_fdm || !g_yasim_initialized) {
        return "FDM not initialized";
    }
    
    yasim::Airplane* airplane = g_fdm->getAirplane();
    if (airplane && airplane->getFailureMsg()) {
        return airplane->getFailureMsg();
    }
    
    return "No failure message";
}

EMSCRIPTEN_KEEPALIVE
void yasim_print_report() {
    if (!g_fdm || !g_yasim_initialized) {
        printf("YASim not initialized\n");
        return;
    }
    
    printf("=== YASim Aircraft Report ===\n");
    
    yasim::Airplane* airplane = g_fdm->getAirplane();
    if (!airplane) {
        printf("No airplane object\n");
        return;
    }
    
    float aoa = airplane->getCruiseAoA() * yasim::RAD2DEG;
    float tail = -1 * airplane->getTailIncidence() * yasim::RAD2DEG;
    float drag = 1000 * airplane->getDragCoefficient();
    
    printf("       Iterations: %d\n", airplane->getSolutionIterations());
    printf(" Drag Coefficient: %.3f\n", drag);
    printf("       Lift Ratio: %.3f\n", airplane->getLiftRatio());
    printf("       Cruise AoA: %.2f degrees\n", aoa);
    printf("   Tail Incidence: %.2f degrees\n", tail);
    
    if (airplane->getFailureMsg()) {
        printf("FAILURE: %s\n", airplane->getFailureMsg());
    } else {
        printf("Aircraft compiled successfully!\n");
    }
}

EMSCRIPTEN_KEEPALIVE
int yasim_load_xml_aircraft(const char* xml_content) {
    if (!g_fdm) {
        printf("Error: YASim FDM not initialized. Call yasim_init() first.\n");
        return 0;
    }
    
    printf("=== Loading Aircraft from XML ===\n");
    printf("XML content length: %d characters\n", (int)strlen(xml_content));

    try {
        // Parse the XML and configure the aircraft
        printf("Parsing content...\n");
        parseXMLContent(std::string(xml_content), g_fdm);
        printf("Finished parsing content!!\n");

        //printf("root element name: %s!!\n", g_fdm->getRootElement()->Name());
        // Debug print the XML structure
        printf("=== Parsed XML Structure ===\n");
        debugPrintXML(g_fdm->root,0);
        printf("==============================\n");

        // Compile the aircraft
        printf("Compiling aircraft model...\n");
        yasim::Airplane* airplane = g_fdm->getAirplane();
        airplane->compile();
        
        // Check for compilation errors
        const char* failMsg = airplane->getFailureMsg();
        if (failMsg) {
            printf("Aircraft compilation failed: %s\n", failMsg);
            return 0;
        }
        
        printf("Aircraft compilation successful!\n");
        printf("Solution iterations: %d\n", airplane->getSolutionIterations());
        printf("Drag coefficient: %.6f\n", airplane->getDragCoefficient());
        
        // Initialize the FDM
        g_fdm->init();
        g_yasim_initialized = true;
        
        printf("YASim FDM with XML aircraft initialized successfully!\n");
        return 1;
        
    } catch (const std::exception& e) {
        printf("Error loading XML aircraft: %s\n", e.what());
        return 0;
    } catch (...) {
        printf("Unknown error loading XML aircraft\n");
        return 0;
    }
}

// Helper function to load XML from a string (for browser File API)
EMSCRIPTEN_KEEPALIVE
int yasim_load_xml_string(const char* xml_string) {
    return yasim_load_xml_aircraft(xml_string);
}

}