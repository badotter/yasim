// wasm_stubs.hpp - Minimal WASM replacements for SimGear/FlightGear dependencies
#ifndef WASM_STUBS_HPP
#define WASM_STUBS_HPP

#include <string>
#include <cstdio>
#include <iostream>
#include <map>
#include <vector>

// ================================
// SimGear logging replacement
// ================================
enum SGLogClass {
    SG_GENERAL = 0,
    SG_FLIGHT,
    SG_INPUT,
    SG_GL3D,
    SG_TERRAIN,
    SG_AUTOPILOT,
    SG_IO,
    SG_SOUND,
    SG_NAVAID,
    SG_INSTR,
    SG_SYSTEMS,
    SG_COCKPIT,
    SG_ENVIRONMENT
};

enum SGLogPriority {
    SG_BULK = 0,
    SG_DEBUG,
    SG_INFO,
    SG_WARN,
    SG_ALERT,
    SG_POPUP,
    SG_DEV_WARN,
    SG_DEV_ALERT
};

// Simple logging for WASM
#define SG_LOG(c, p, msg) \
    do { \
        std::cout << "[" << #c << "][" << #p << "] " << msg << std::endl; \
    } while(0)

// ================================
// Math constants and utilities
// ================================
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Note: DEG2RAD and RAD2DEG are already defined in yasim-common.hpp in yasim namespace

// ================================
// BVHMaterial stub
// ================================
namespace simgear {
    class BVHMaterial {
    public:
        BVHMaterial() {}
        
        // Basic material properties
        float getFriction() const { return 1.0f; }
        float get_friction_factor() const { return 1.0f; }
        float getRollingFriction() const { return 0.02f; }
        float get_rolling_friction() const { return 0.02f; }
        float getBumpiness() const { return 0.0f; }
        float get_bumpiness() const { return 0.0f; }
        bool getSolid() const { return true; }
        bool get_solid() const { return true; }
        
        // Load/resistance properties
        double get_load_resistance() const { return 1e30; } // Very high default
        double get_load_capacity() const { return 1e30; }   // Very high default
        
        // Surface type detection
        bool solid_is_prop() const { return false; } // Not a lake/ice surface
        
        // Additional properties that might be used
        float getDensity() const { return 1.0f; }
        bool getWater() const { return false; }
        bool getIce() const { return false; }
    };
}

// ================================
// FGInterface stub for Ground callback
// ================================
class FGInterface {
public:
    FGInterface() {}
    virtual ~FGInterface() {}
    
    // Minimal ground interaction stubs
    virtual void get_agl_m(double t, const double pos[3], int max_altitudes,
                          double contact_point[3], double plane[4],
                          double vel[3], double angvel[3],
                          const simgear::BVHMaterial*& material,
                          unsigned int& body) {
        // Default flat ground at z=0
        contact_point[0] = pos[0];
        contact_point[1] = pos[1]; 
        contact_point[2] = 0.0;
        
        plane[0] = 0.0; plane[1] = 0.0; plane[2] = 1.0; plane[3] = 0.0;
        vel[0] = vel[1] = vel[2] = 0.0;
        angvel[0] = angvel[1] = angvel[2] = 0.0;
        body = 0;
        
        static simgear::BVHMaterial default_material;
        material = &default_material;
    }
    
    virtual bool get_body_m(double t, unsigned int body,
                           double bodyToWorld[16],
                           double linearVel[3], double angularVel[3]) {
        // Identity matrix for body transform
        for(int i = 0; i < 16; i++) bodyToWorld[i] = 0.0;
        bodyToWorld[0] = bodyToWorld[5] = bodyToWorld[10] = bodyToWorld[15] = 1.0;
        
        linearVel[0] = linearVel[1] = linearVel[2] = 0.0;
        angularVel[0] = angularVel[1] = angularVel[2] = 0.0;
        return true;
    }
    
    virtual bool caught_wire_m(double t, const double pos[4][3]) { return false; }
    virtual bool get_wire_ends_m(double t, double end[2][3], double vel[2][3]) { return false; }
    virtual void release_wire() {}
    virtual float get_cat_m(double t, const double pos[3], double end[2][3], double vel[2][3]) { return 1e6f; }
};

// ================================
// Error handling
// ================================
class sg_error {
public:
    sg_error(const std::string& msg) : _msg(msg) {}
    const std::string& what() const { return _msg; }
private:
    std::string _msg;
};

// ================================
// XML Parser stub interfaces  
// ================================
class XMLAttributes {
public:
    virtual const char* getValue(const char* name) const = 0;
    virtual int size() const = 0;
    virtual const char* getName(int i) const = 0;
    virtual const char* getValue(int i) const = 0;
    virtual bool hasAttribute(const char* name) const = 0;
};

class XMLVisitor {
public:
    virtual void startElement(const char* name, const XMLAttributes &atts) = 0;
    virtual void endElement(const char* name) = 0;
    virtual ~XMLVisitor() {}
};

// Minimal property node for WASM
class WASMPropertyNode {
private:
    std::string _name;
    double _value;
    std::map<std::string, WASMPropertyNode*> _children;
    
public:
    WASMPropertyNode(const std::string& name = "") : _name(name), _value(0.0) {}
    ~WASMPropertyNode() {
        for (auto& child : _children) {
            delete child.second;
        }
    }
    
    double getDoubleValue() const { return _value; }
    float getFloatValue() const { return (float)_value; }
    bool getBoolValue() const { return _value != 0.0; }
    void setDoubleValue(double v) { _value = v; }
    void setFloatValue(float v) { _value = v; }
    void setBoolValue(bool v) { _value = v ? 1.0 : 0.0; }
    
    WASMPropertyNode* getChild(const char* name, bool create = false) {
        return getChild(std::string(name), create);
    }
    
    WASMPropertyNode* getChild(const std::string& name, bool create = false) {
        auto it = _children.find(name);
        if (it != _children.end()) return it->second;
        if (create) {
            _children[name] = new WASMPropertyNode(name);
            return _children[name];
        }
        return nullptr;
    }
    
    WASMPropertyNode* getChild(const char* name, int index, bool create = false) {
        char buf[256];
        snprintf(buf, sizeof(buf), "%s[%d]", name, index);
        return getChild(std::string(buf), create);
    }
};

// Global property functions for WASM compatibility
WASMPropertyNode* fgGetNode(const char* path, bool create = false);
WASMPropertyNode* fgGetNode(const char* path, int index, bool create = false);
bool fgSetDouble(const char* name, double value);
bool fgSetFloat(const char* name, float value);  
bool fgSetBool(const char* name, bool value);
bool fgSetString(const char* name, const char* value);
double fgGetDouble(const char* name, double def = 0.0);
float fgGetFloat(const char* name, float def = 0.0f);
bool fgGetBool(const char* name, bool def = false);

#endif // WASM_STUBS_HPP