#ifndef _BODYENVIRONMENT_HPP
#define _BODYENVIRONMENT_HPP

#include "Math.hpp"

namespace yasim {

// This structure represents the complete state of a body.  It is used
// both to report the existing state and to specify a new one.
// Everything is in local coordinates: velocities relative to body,
// positions and vectors relative to local origin (c.g.), etc.
struct State {
    double pos[3] {0, 0, 0};    // position
    float  orient[9]  {1,0,0,  0,1,0,  0,0,1}; // global->local xform matrix
    float  v[3] {0, 0, 0};      // velocity
    float  rot[3] {0, 0, 0};    // rotational velocity
    float  acc[3] {0, 0, 0};    // acceleration
    float  racc[3] {0, 0, 0};   // rotational acceleration
    double dt {0};              // time offset

    
    //float dt;          // length of time being integrated

    // Utility methods.  Note that because they rely on "orient", they
    // assume that this field has been initialized.  Currently, the only
    // code that uses this structure does not set up this field:
    // orientation is held by other objects using more complicated
    // representations (quaternions, etc.)

    // Takes a vector specified in the global coordinate system and
    // "corrects" it to the local coordinate system (i.e. rotates by
    // the orientation matrix).
    void globalToLocal(float* global, float* out) { 
      Math::vmul33(orient, global, out); }

    void localToGlobal(float* local, float* out) { 
      Math::tmul33(orient, local, out); }

    void posLocalToGlobal(double* local, double* out) {
      out[0] = pos[0] + orient[0]*local[0] + orient[1]*local[1] + orient[2]*local[2];
      out[1] = pos[1] + orient[3]*local[0] + orient[4]*local[1] + orient[5]*local[2];
      out[2] = pos[2] + orient[6]*local[0] + orient[7]*local[1] + orient[8]*local[2];
    }

    void posGlobalToLocal(double* global, double* out) {
      double tmp[3];
      tmp[0] = global[0] - pos[0];
      tmp[1] = global[1] - pos[1]; 
      tmp[2] = global[2] - pos[2];
      out[0] = orient[0]*tmp[0] + orient[3]*tmp[1] + orient[6]*tmp[2];
      out[1] = orient[1]*tmp[0] + orient[4]*tmp[1] + orient[7]*tmp[2];
      out[2] = orient[2]*tmp[0] + orient[5]*tmp[1] + orient[8]*tmp[2];
    }

    // Convert a plane (4-vector: ax+by+cz+d=0) from global to local coordinates
    void planeGlobalToLocal(double* global, float* out) {
      // Transform the normal vector
      out[0] = orient[0]*global[0] + orient[3]*global[1] + orient[6]*global[2];
      out[1] = orient[1]*global[0] + orient[4]*global[1] + orient[7]*global[2];
      out[2] = orient[2]*global[0] + orient[5]*global[1] + orient[8]*global[2];
      // Transform the distance
      out[3] = global[3] + pos[0]*global[0] + pos[1]*global[1] + pos[2]*global[2];
    }

    // Set up a "non-flying" orientation for analysis purposes.
    void setupOrientationFromAoa(float aoa) {
        float cosAoa = Math::cos(aoa);
        float sinAoa = Math::sin(aoa);
        orient[0] =  cosAoa; orient[1] = 0; orient[2] = sinAoa;
        orient[3] =  0;      orient[4] = 1; orient[5] = 0;
        orient[6] = -sinAoa; orient[7] = 0; orient[8] = cosAoa;
    }

    void setupSpeedAndPosition(float speed, float gla) {
      v[0] = speed*Math::cos(gla); 
      v[1] = -speed*Math::sin(gla); 
      v[2] = 0;
      for(int i=0; i<3; i++) {
        pos[i] = rot[i] = acc[i] = racc[i] = 0;
      }
      
      pos[2] = 1;
    }

    void setupState(float aoa, float speed, float gla) {
        setupOrientationFromAoa(aoa);
        setupSpeedAndPosition(speed, gla);
    }
};

//
// Objects implementing this interface are responsible for calculating
// external forces on a RigidBody object.  These will then be used by
// an Integrator to decide on a new solution to the state equations,
// which will be reported to the BodyEnvironment for further action.
//
class BodyEnvironment
{
public:
    // This method inspects the "environment" in which a RigidBody
    // exists, calculates forces and torques on the body, and sets
    // them via addForce()/addTorque().  Because this method is called
    // multiple times ("trials") as part of a Runge-Kutta integration,
    // this is NOT the place to make decisions about anything but the
    // forces on the object.  Note that the acc and racc fields of the
    // passed-in State object are undefined! (They are calculed BY
    // this method).
    virtual void calcForces(State* state) = 0;

    // Called when the RK4 integrator has determined a "real" new
    // point on the curve of life.  Any side-effect producing checks
    // of body state vs. the environment can happen here (crashes,
    // etc...).
    virtual void newState(State* state) = 0;

    virtual ~BodyEnvironment() {} // #!$!?! gcc warning...
};

}; // namespace yasim
#endif // _BODYENVIRONMENT_HPP