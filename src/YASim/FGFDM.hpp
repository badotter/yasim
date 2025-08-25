#ifndef _FGFDM_HPP
#define _FGFDM_HPP

// WASM-compatible replacements for SimGear dependencies
#include "wasm_stubs.hpp"
#include "wasm_property_system.hpp"

#include "Airplane.hpp"
#include "Vector.hpp"

#include "tinyxml2.h"
using namespace tinyxml2;

#include <map>
#include <set>
#include <string>
#include <functional>

namespace yasim {

class Wing;
class Version;
class Turbulence;

// WASM XML parsing interface (already defined in wasm_stubs.hpp)
// Minimal property node for WASM (already defined in wasm_stubs.hpp)

// This class forms the "glue" to the FlightGear codebase.  It handles
// parsing of XML airplane files, interfacing to the properties
// system, and providing data for the use of the FGInterface object.
class FGFDM : public XMLVisitor {
public:
    FGFDM();
    ~FGFDM();
    void init();
    void iterate(float dt);
    void getExternalInput(float dt=1e6);

    Airplane* getAirplane();

    bool loadAircraftFromXML(const std::string& xml);

    // XML parsing callback from XMLVisitor
    virtual void startElement(const char* name, const XMLAttributes &atts);
    virtual void endElement(const char* name);
    XMLElement* getRootElement() { return root; }

    //bool loadConfig(const char* filename);

    float getVehicleRadius(void) const { return _vehicle_radius; }
    
    void property_associations(
            std::function<void(const std::string& from, const std::string& to)> fn
            );

    XMLDocument* doc;
    XMLElement* root;

private:

    struct EngRec {
        std::string prefix;
        Thruster* eng {nullptr};
    };
    struct WeightRec {
        std::string prop;
        float size {0};
        int handle {0};
    };
    struct ControlOutput {
        int handle {0};
        WASMPropertyNode* prop {nullptr};  // Using WASM property system
        ControlMap::ControlType control;
        bool left {false};
        float min {0};
        float max {0};
    };

    void parseAirplane(const XMLAttributes* a);
    void parseApproachCruise(const XMLAttributes* a, const char* name);
    void parseSolveWeight(const XMLAttributes* a);
    void parseCockpit(const XMLAttributes* a);

    void setOutputProperties(float dt);

    void parseRotor(const XMLAttributes* a, const char* name);
    void parseRotorGear(const XMLAttributes* a);
    void parseWing(const XMLAttributes* a, const char* name, Airplane* airplane);
    int parseOutput(const char* name);
    void parseWeight(const XMLAttributes* a);
    void parseStall(const XMLAttributes* a);
    void parseFlap(const XMLAttributes* a, const char* name);

    void parseTurbineEngine(const XMLAttributes* a);
    void parsePistonEngine(const XMLAttributes* a);
    void parseElectricEngine(const XMLAttributes* a);
    void parsePropeller(const XMLAttributes* a);
    void parseThruster(const XMLAttributes* a);
    void parseJet(const XMLAttributes* a);
    //void parseHitch(const XMLAttributes* a);
    //void parseTow(const XMLAttributes* a);
    //void parseWinch(const XMLAttributes* a);
    void parseGear(const XMLAttributes* a);
    void parseHook(const XMLAttributes* a);
    void parseLaunchbar(const XMLAttributes* a);
    void parseFuselage(const XMLAttributes* a);
    void parseTank(const XMLAttributes* a);
    void parseBallast(const XMLAttributes* a);
    void parseControlSetting(const XMLAttributes* a);
    void parseControlIn(const XMLAttributes* a);
    void parseControlOut(const XMLAttributes* a);
    void parseControlSpeed(const XMLAttributes* a);

    // Helper functions
    int attri(const XMLAttributes* atts, const char* attr);
    int attri(const XMLAttributes* atts, const char* attr, int def);
    float attrf(const XMLAttributes* atts, const char* attr);
    float attrf(const XMLAttributes* atts, const char* attr, float def);
    void attrf_xyz(const XMLAttributes* atts, float* out);
    double attrd(const XMLAttributes* atts, const char* attr);
    double attrd(const XMLAttributes* atts, const char* attr, double def);
    bool attrb(const XMLAttributes* atts, const char* attr);

    // The core Airplane object we manage.
    Airplane _airplane;

    // Aerodynamic turbulence model
    Turbulence* _turb;

    // Settable weights
    Vector _weights;

    // Engine types.  Contains an EngRec structure.
    Vector _thrusters;

    // Output properties for the ControlMap
    Vector _controlOutputs;

    // Radius of the vehicle, for intersection testing.
    float _vehicle_radius;

    // WASM-specific members for XML parsing state
    void* _currObj;
    int _wingSection;
    Airplane::Configuration _airplaneCfg;
    int _nextEngine {0};
    int _xml_depth {0};
    int _xml_last_control_depth {0};
    
    // All the FlightGear property nodes - now using WASM property system
    class FuelProps {
    public:
        SGPropertyNode_ptr _out_of_fuel;
        SGPropertyNode_ptr _fuel_consumed_lbs;
    };
    
    class ThrusterProps {
    public:
        SGPropertyNode_ptr _running, _cranking;
        SGPropertyNode_ptr _prop_thrust, _thrust_lbs, _fuel_flow_gph;
        SGPropertyNode_ptr _rpm, _torque_ftlb, _mp_osi, _mp_inhg;
        SGPropertyNode_ptr _oil_temperature_degf, _boost_gauge_inhg;
        SGPropertyNode_ptr _n1, _n2, _epr, _egt_degf;
    };
    
    SGPropertyNode_ptr _turb_magnitude_norm, _turb_rate_hz;
    SGPropertyNode_ptr _gross_weight_lbs;
    SGPropertyNode_ptr _cg_x, _cg_y, _cg_z;
    SGPropertyNode_ptr _yasimN;
    
    std::vector<SGPropertyNode_ptr> _tank_level_lbs;
    std::vector<ThrusterProps> _thrust_props;
    std::vector<FuelProps> _fuel_props;
    
    SGPropertyNode_ptr _vxN, _vyN, _vzN;
    SGPropertyNode_ptr _vrxN, _vryN, _vrzN;
    SGPropertyNode_ptr _axN, _ayN, _azN;
    SGPropertyNode_ptr _arxN, _aryN, _arzN;
    SGPropertyNode_ptr _cg_xmacN;
    
    // Property association tracking for WASM
    std::map<std::string, std::set<std::string>> _control_to_input_properties;
    std::map<std::string, std::set<std::string>> _control_to_output_properties;
    std::map<std::string, std::set<std::string>> _property_to_properties;
    
    // Root property node for WASM
    WASMPropertyNode* _root_prop;
};

}; // namespace yasim

#endif // _FGFDM_HPP