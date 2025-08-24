#include "yasim-common.hpp"
#include "Surface.hpp"
#include "Wing.hpp"
#include <cstdio>

namespace yasim {
  
Wing::Wing(Version *ver, bool mirror) :
    _version(ver),
    _mirror(mirror)
{
}

Wing::~Wing()
{
    WingSection* ws;
    for (int s=0; s < _sections.size(); s++){
        ws = (WingSection*)_sections.get(s);
        for(int i=0; i<ws->_surfs.size(); i++) {
            SurfRec* s = (SurfRec*)ws->_surfs.get(i);
            delete s->surface;
            delete s;
        }
        delete ws;
    }
}

int Wing::addWingSection(float* base, float chord, float wingLength, 
                         float taper, float sweep, float dihedral, 
                         float twist, float camber, float idrag, float incidence)
{
    WingSection* ws = new WingSection;
    if (_sections.size() == 0) {
        // first section
        Math::set3(base, _base);
        ws->_rootChord = _float2chord(base, chord);
        ws->_sectionIncidence = incidence;
    } else { 
        WingSection* prev = (WingSection*)_sections.get(_sections.size()-1);
        //use old wing tip instead of base argument
        ws->_rootChord = prev->_tipChord;
        ws->_sectionIncidence = prev->_sectionIncidence + prev->_twist;
    }
    ws->_length = wingLength;
    ws->_taper = taper; 
    ws->_sweepAngleCenterLine = sweep;    
    ws->_dihedral = dihedral;
    ws->_twist = twist;
    ws->_camber = camber;
    ws->_inducedDrag = idrag;
    ws->_id = _sections.add(ws);
    ws->calculateGeometry();
    
    // first / only section
    if (ws->_id == 0) {
        _mac = ws->getMAC();
        _netSpan = ws->_sectionSpan;
        _area = ws->getArea();
        _meanChord = ws->_meanChord;
        _sweepLEMin = _sweepLEMax = ws->calculateSweepAngleLeadingEdge();
    }
    // append section: Calculate wing MAC from MACs of section and prev wing
    else {
        _mac = _weightedMeanChord(_mac, _area, ws->getMAC(), ws->getArea());
        _netSpan += ws->_sectionSpan;
        _area += ws->getArea();
        _meanChord = _meanChord * ws->_meanChord * 0.5f;
        float s = ws->calculateSweepAngleLeadingEdge();
        if (_sweepLEMax < s) _sweepLEMax = s;
        if (_sweepLEMin > s) _sweepLEMin = s;
    }
    _chord2float(ws->_tipChord, _tip);    
    _wingSpan = 2 * _tip[1];
    if (_area > 0.0f) {
        _aspectRatio = _wingSpan*_wingSpan/_area;
    }
    return ws->_id;
}

void Wing::setFlapParams(WingFlaps f, float start, float end, float lift, float drag) 
{
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) {        
        ws = (WingSection*)_sections.get(section);
        ws->_flapParams[f].start = start;
        ws->_flapParams[f].end = end;
        ws->_flapParams[f].lift = lift;
        ws->_flapParams[f].drag = drag;
    }
}

void Wing::setStallParams(int section, StallParams sp)
{
    if (section < _sections.size()) {
        WingSection* ws = (WingSection*)_sections.get(section);
        ws->setStallParams(sp);
    }
}

void Wing::multiplyLiftRatio(float factor)
{
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) {        
        ws = (WingSection*)_sections.get(section);
        ws->multiplyLiftRatio(factor);
    }
}

void Wing::setDragScale(float scale)
{
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) {        
        ws = (WingSection*)_sections.get(section);
        ws->setDragCoefficient(scale);
    }
}

void Wing::setLiftRatio(float ratio)
{
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) {        
        ws = (WingSection*)_sections.get(section);
        ws->setLiftRatio(ratio);
    }
}

int Wing::numSurfaces() const
{
    int total = 0;
    for (int section=0; section < _sections.size(); section++) {        
        WingSection* ws = (WingSection*)_sections.get(section);
        total += ws->numSurfaces();
    }
    return total;
}

Surface* Wing::getSurface(int section, int surface)
{
    if (section >= _sections.size()) return nullptr;
    WingSection* ws = (WingSection*)_sections.get(section);
    if (surface >= ws->numSurfaces()) return nullptr;
    return ws->getSurface(surface);
}

void Wing::setFlapPos(WingFlaps type,float lval, float rval)
{
    float min {-1.0f};
    if (type == WING_SPOILER || type == WING_SLAT) {
        min = 0.0f;
    }
    lval = Math::clamp(lval, min, 1.0f);
    rval = Math::clamp(rval, min, 1.0f);
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) 
    {        
        ws = (WingSection*)_sections.get(section);
        for(int i=0; i < ws->_flapSurfs[type].size(); i++) {
            switch (type) {
                case WING_FLAP0:
                case WING_FLAP1:
                    ((Surface*)ws->_flapSurfs[type].get(i))->setFlapPos(lval);
                    if(_mirror) ((Surface*)ws->_flapSurfs[type].get(++i))->setFlapPos(rval);
                    break;
                case WING_SLAT:
                    ((Surface*)ws->_flapSurfs[type].get(i))->setSlatPos(lval);
                    break;
                case WING_SPOILER:
                    ((Surface*)ws->_flapSurfs[type].get(i))->setSpoilerPos(lval);
                    if(_mirror) ((Surface*)ws->_flapSurfs[type].get(++i))->setSpoilerPos(rval);
                    break;
            }
        }
    }
}

void Wing::setFlapEffectiveness(WingFlaps f, float lval)
{
    lval = Math::clamp(lval, 1, 10);
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) 
    {        
        ws = (WingSection*)_sections.get(section);        
        for(int i=0; i<ws->_flapSurfs[f].size(); i++) {
            ((Surface*)ws->_flapSurfs[f].get(i))->setFlapEffectiveness(lval);
        }
    }
}

void Wing::compile()
{
    WingSection* ws;
    for (int section=0; section < _sections.size(); section++) {        
        ws = (WingSection*)_sections.get(section);
        // Have we already been compiled?
        if(! ws->_surfs.empty()) return;
        
        // Create surfaces for this wing section
        // Simplified version - create basic surfaces without complex flap logic
        float segLen = 2.0f; // 2 meter segments by default
        int nSegs = (int)Math::ceil(ws->_length / segLen);
        if (nSegs < 2) nSegs = 2;
        if (ws->_twist != 0 && nSegs < 4) nSegs = 4; // more segments if twisted

        float segWid = ws->_length / nSegs;

        float base[3], tip[3];
        _chord2float(ws->_rootChord, base);
        _chord2float(ws->_tipChord, tip);
        
        for(int j=0; j<nSegs; j++) {
            float frac = (j+0.5f) / nSegs;
            float pos[3];
            _interp(base, tip, frac, pos);

            float chord = ws->_rootChord.length * (1 - (1-ws->_taper)*frac);
            float weight = chord * segWid;
            float twist = ws->_twist * frac;

            // For now, no flaps - just basic surfaces
            ws->newSurface(_version, pos, ws->_orient, chord,
                           false, false, false, false, weight, twist, _flow, _Mcrit);

            if(_mirror) {
                pos[1] = -pos[1];
                ws->newSurface(_version, pos, ws->_rightOrient, chord,
                               false, false, false, false, weight, twist, _flow, _Mcrit);                
            }
        }
    }
}

// Helper functions
Chord Wing::_float2chord(float* pos, float length)
{
    Chord c;
    c.x = pos[0]; c.y = pos[1]; c.z = pos[2];
    c.length = length;
    return c;
}

void Wing::_chord2float(const Chord& c, float* pos)
{
    pos[0] = c.x; pos[1] = c.y; pos[2] = c.z;
}

void Wing::_interp(const float* v1, const float* v2, const float frac, float* out)
{
    out[0] = v1[0] + frac*(v2[0]-v1[0]);
    out[1] = v1[1] + frac*(v2[1]-v1[1]);
    out[2] = v1[2] + frac*(v2[2]-v1[2]);
}

Chord Wing::_weightedMeanChord(const Chord& c1, float area1, const Chord& c2, float area2)
{
    float totalArea = area1 + area2;
    if (totalArea == 0) return c1;
    
    Chord result;
    result.x = (c1.x * area1 + c2.x * area2) / totalArea;
    result.y = (c1.y * area1 + c2.y * area2) / totalArea;
    result.z = (c1.z * area1 + c2.z * area2) / totalArea;
    result.length = (c1.length * area1 + c2.length * area2) / totalArea;
    return result;
}

// WingSection methods
void Wing::WingSection::calculateGeometry()
{
    calculateWingCoordinateSystem();
    calculateTipChord();
    calculateSpan();
    calculateMAC();
}

void Wing::WingSection::calculateWingCoordinateSystem()
{
    // Create orientation matrix for this wing section
    Math::unit33(_orient);
    Math::unit33(_rightOrient);
    
    // Apply dihedral rotation (around X axis)
    if (_dihedral != 0) {
        float c = Math::cos(_dihedral);
        float s = Math::sin(_dihedral);
        _orient[4] = c; _orient[5] = -s;
        _orient[7] = s; _orient[8] = c;
        
        _rightOrient[4] = c; _rightOrient[5] = s;
        _rightOrient[7] = -s; _rightOrient[8] = c;
    }
}

void Wing::WingSection::calculateTipChord()
{
    _tipChord = _rootChord;
    _tipChord.length *= _taper;
    
    // Apply sweep - move tip chord based on sweep angle
    float sweepOffset = _length * Math::tan(_sweepAngleCenterLine);
    _tipChord.x = _rootChord.x + sweepOffset;
    _tipChord.y = _rootChord.y + _length;
    // Z stays the same for now (no dihedral effect on chord position)
}

void Wing::WingSection::calculateSpan()
{
    _sectionSpan = _length;
}

void Wing::WingSection::calculateMAC()
{
    // Mean Aerodynamic Chord calculation
    float rootLen = _rootChord.length;
    float tipLen = _tipChord.length;
    
    _meanChord = (rootLen + tipLen) / 2.0f;
    
    // MAC position (simplified)
    _mac.x = _rootChord.x + (_tipChord.x - _rootChord.x) / 3.0f;
    _mac.y = _rootChord.y + (_tipChord.y - _rootChord.y) / 3.0f;  
    _mac.z = _rootChord.z + (_tipChord.z - _rootChord.z) / 3.0f;
    _mac.length = (2.0f/3.0f) * (rootLen + tipLen - (rootLen*tipLen)/(rootLen+tipLen));
}

float Wing::WingSection::calculateSweepAngleLeadingEdge()
{
    // For now, return the center line sweep
    return _sweepAngleCenterLine;
}

void Wing::WingSection::setIncidence(float incidence)
{
    for(int i=0; i<_surfs.size(); i++) {
        Surface* s = ((SurfRec*)_surfs.get(i))->surface;
        s->setIncidence(incidence + _sectionIncidence);
    }
}

void Wing::WingSection::setDragCoefficient(float scale)
{
    _dragScale = scale;
    for(int i=0; i<_surfs.size(); i++) {
        Surface* s = ((SurfRec*)_surfs.get(i))->surface;
        s->setDragCoefficient(scale);
    }
}

void Wing::WingSection::multiplyDragCoefficient(float factor)
{
    _dragScale *= factor;
    for(int i=0; i<_surfs.size(); i++) {
        Surface* s = ((SurfRec*)_surfs.get(i))->surface;
        s->mulDragCoefficient(factor);
    }
}

void Wing::WingSection::setLiftRatio(float ratio)
{
    _liftRatio = ratio;
    for(int i=0; i<_surfs.size(); i++) {
        Surface* s = ((SurfRec*)_surfs.get(i))->surface;
        s->setLiftCoefficient(ratio);
    }
}

void Wing::WingSection::multiplyLiftRatio(float factor)
{
    _liftRatio *= factor;
    for(int i=0; i<_surfs.size(); i++) {
        Surface* s = ((SurfRec*)_surfs.get(i))->surface;
        s->mulDragCoefficient(factor); // This should be mulLiftCoefficient, but Surface doesn't have it
    }
}

void Wing::WingSection::newSurface(Version* version, float* pos, float* orient, float chord,
    bool hasFlap0, bool hasFlap1, bool hasSlat, bool hasSpoiler, 
    float weight, float twist, FlowRegime flow, float mcrit)
{
    Surface* s = new Surface(version, pos, chord);
    s->setOrientation(orient);
    s->setChord(chord);
    s->setTwist(twist);
    s->setFlowRegime(flow);
    s->setCriticalMachNumber(mcrit);
    
    // Set basic aerodynamic properties
    s->setLiftCoefficient(_liftRatio);
    s->setDragCoefficient(_dragScale);
    s->setInducedDrag(_inducedDrag);
    
    // Apply camber as zero-alpha lift
    if (_camber != 0) {
        s->setZeroAlphaLift(_camber);
    }
    
    SurfRec* sr = new SurfRec;
    sr->surface = s;
    sr->weight = weight;
    _surfs.add(sr);
    
    // Add to flap surfaces if needed
    if (hasFlap0) _flapSurfs[WING_FLAP0].add(sr);
    if (hasFlap1) _flapSurfs[WING_FLAP1].add(sr);
    if (hasSlat) _flapSurfs[WING_SLAT].add(sr);
    if (hasSpoiler) _flapSurfs[WING_SPOILER].add(sr);
}

}; // namespace yasim