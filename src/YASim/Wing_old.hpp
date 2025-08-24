#ifndef _WING_HPP
#define _WING_HPP

#include "yasim-common.hpp"
#include "Vector.hpp"
#include "Version.hpp"
#include "Math.hpp"

namespace yasim {

class Surface;

struct FlapParams {
    float start {0};
    float end {0};
    float lift {0}; 
    float drag {0};
    float aoa {0};
};

struct StallParams {
    float aoa {0};
    float width {0};
    float peak {0};
};

// position and length of a chord line
struct Chord {
    float x {0};
    float y {0};
    float z {0};
    float length {0};
};

enum WingFlaps {
    WING_FLAP0,
    WING_FLAP1,
    WING_SPOILER,
    WING_SLAT,
};

enum FlowRegime {
    FLOW_SUBSONIC,
    FLOW_TRANSONIC
};

class Wing {
    struct SurfRec { 
        Surface* surface; 
        float weight; 
    };
    
    struct WingSection {
        int _id;
        /// length and midpoint (not leading edge!) of root chord
        Chord _rootChord;
        /// length is distance from base to tip, not wing span
        float _length {0};
        float _taper {1};
        /// sweep of center line, not leading edge!
        float _sweepAngleCenterLine {0}; 
        float _dihedral {0};
        float _twist {0};
        float _camber {0}; 
        float _inducedDrag {1};

        StallParams _stallParams;

        ///fixed incidence of section as given in config XML
        float _sectionIncidence {0};
        float _dragScale {1};
        float _liftRatio {1};

        FlapParams _flapParams[4]; // 4 = sizeof(WingFlaps)

        // calculated from above
        float _orient[9];
        float _rightOrient[9];
        Chord _tipChord;
        /// std. mean chord
        float _meanChord {0}; 
        /// mean aerodynamic chord, (x,y) leading edge!
        Chord _mac; 
        float _sectionSpan {0};
        /// all SurfRec of this wing
        Vector _surfs;      
        /// surfaces having a certain type of flap (flap, slat, spoiler)
        Vector _flapSurfs[4]; // 4 = sizeof(WingFlaps)
        
        void calculateGeometry();
        void calculateWingCoordinateSystem();
        void calculateTipChord();
        void calculateSpan();
        void calculateMAC();
        float calculateSweepAngleLeadingEdge();
        /// update surfaces of wing section to (incidence + _sectionIncidence)
        /// e.g. for rotating hstab 
        void setIncidence(float incidence);
        // parameters for stall curve
        void setStallParams(StallParams sp) { _stallParams = sp; }

        // valid only after Wing::compile() was called
        Chord getMAC() const { return _mac; };
        float getMACx() const { return _mac.x; };
        float getMACy() const { return _mac.y; };
        float getMACz() const { return _mac.z; };
        float getArea() const { return _sectionSpan*_meanChord; };
        void setDragCoefficient(float scale);
        void multiplyDragCoefficient(float factor);
        // The ratio of force along the Z (lift) direction of each wing
        // segment to that along the X (drag) direction.
        void setLiftRatio(float ratio);
        void multiplyLiftRatio(float factor);
        float getLiftRatio() const { return _liftRatio; };

        void newSurface(Version* _version, float* pos, float* orient, float chord,
            bool hasFlap0, bool hasFlap1, bool hasSlat, bool hasSpoiler, 
            float weight, float twist, FlowRegime flow, float mcrit);
        int numSurfaces() const { return _surfs.size(); }
        Surface* getSurface(int n) { return ((SurfRec*)_surfs.get(n))->surface; }
        float getSurfaceWeight(int n) const { return ((SurfRec*)_surfs.get(n))->weight; }
    }; //struct WingSection

    //-- wing member variables --    
    Version* _version;
    bool _mirror {false};
    Vector _sections;
    // midpoint (not leading edge!) of wing root chord
    float _base[3] {0,0,0};
    // midpoint (not leading edge!) of wing tip chord
    float _tip[3] {0,0,0}; 
    float _wingSpan {0};
    float _netSpan {0};
    float _aspectRatio {1};
    float _meanChord {0};
    Chord _mac;
    float _area {0};
    float _sweepLEMin {0};
    float _sweepLEMax {0};

    FlowRegime _flow {FLOW_SUBSONIC};
    float _Mcrit {0.7f}; 

public:
    Wing(Version* version, bool mirror=true);
    ~Wing();

    // Do not call this method twice!
    void compile();

    void multiplyLiftRatio(float factor);
    void setDragScale(float scale);
    void setLiftRatio(float ratio);

    int addWingSection(float* base, float chord, float wingLength, 
                      float taper = 1, float sweep = 0, float dihedral = 0,
                      float twist = 0, float camber = 0, float idrag = 1,
                      float incidence = 0);

    void setFlapParams(WingFlaps f, float start, float end, float lift, float drag);
    void setStallParams(int section, StallParams sp);
    void setFlowRegime(FlowRegime flow) { _flow = flow; }
    void setCriticalMachNumber(float mcrit) { _Mcrit = mcrit; }

    // valid only after Wing::compile() was called
    float getWingSpan() const { return _wingSpan; }
    float getArea() const { return _area; }
    float getAspectRatio() const { return _aspectRatio; }
    float getMeanChord() const { return _meanChord; }
    Chord getMAC() const { return _mac; }

    int numSections() const { return _sections.size(); }
    int numSurfaces() const;
    Surface* getSurface(int section, int surface);
    void setFlapPos(WingFlaps type, float lval, float rval = 0);
    void setFlapEffectiveness(WingFlaps f, float lval);
    
private:
    Chord _float2chord(float* pos, float length);
    void _chord2float(const Chord& c, float* pos);
    void _interp(const float* v1, const float* v2, const float frac, float* out);
    Chord _weightedMeanChord(const Chord& c1, float area1, const Chord& c2, float area2);
};

}; // namespace yasim
#endif // _WING_HPP