#include "Integrator.hpp"

namespace yasim {

// Number of iterations to use in the RK4 integrator
const int NITER = 4;
static const float TIMESTEP[NITER] = { 0, 0.5, 0.5, 1 };
static const float WEIGHTS[NITER] = { 1.0/6, 1.0/3, 1.0/3, 1.0/6 };

void Integrator::calcNewInterval()
{
    int i;

    double pos[NITER][3];  // Keep position as double for precision
    float ori[NITER][9];
    float vel[NITER][3], acc[NITER][3];
    float rot[NITER][3], rac[NITER][3];

    // Save the initial conditions.
    float *currVel = _s.v; float *currRot = _s.rot;
    float *currAcc = acc[0];  float *currRac = rac[0];

    // Do a the RK4 algorithm.  This looks a lot scarier than it is.
    // I've unrolled the loop to be explicit about what gets passed where.
    
    for(i=0; i<NITER; i++) {
        float dt = _dt * TIMESTEP[i];
        float tmp[3];

        // "add" rotation to orientation (generate a rotation matrix)
        float rotmat[9];
        rotMatrix(currRot, dt, rotmat);
        Math::mmul33(_s.orient, rotmat, ori[i]);

        // add velocity to (original!) position
        int j;
        for(j=0; j<3; j++) pos[i][j] = _s.pos[j];
        extrapolatePosition(pos[i], currVel, dt, _s.orient, ori[i]);

        // add acceleration to (original!) velocity
        Math::set3(currAcc, tmp); 
        Math::mul3(dt, tmp, tmp);
        Math::add3(_s.v, tmp, vel[i]);

        // add rotational acceleration to rotation
        Math::set3(currRac, tmp); 
        Math::mul3(dt, tmp, tmp);
        Math::add3(_s.rot, tmp, rot[i]);

        //
        // Tell the environment to generate new forces on the body,
        // extract the accelerations, and convert to vectors in the
        // global frame.
        //
        _body->reset();

        // FIXME.  Copying into a state object is clumsy!  The
        // per-coordinate arrays should be changed into a single array
        // of State objects.  Ick.
        State stmp;
        for(j=0; j<3; j++) {
            stmp.pos[j] = pos[i][j];
            stmp.v[j] = vel[i][j];
            stmp.rot[j] = rot[i][j];
        }
        for(j=0; j<9; j++)
            stmp.orient[j] = ori[i][j];
        stmp.dt = dt - _dt;
        _env->calcForces(&stmp);

        _body->getAccel(acc[i]);
        _body->getAngularAccel(rac[i]);
        l2gVector(_s.orient, acc[i], acc[i]);
        l2gVector(_s.orient, rac[i], rac[i]);

        //
        // Save the resulting derivatives for the next iteration
        // 
        currVel = vel[i]; currAcc = acc[i];
        currRot = rot[i]; currRac = rac[i];
    }

    // Average the resulting derivatives together according to their
    // weights.  Yes, we're "averaging" rotations, which isn't
    // stricly correct -- rotations live in a non-cartesian space.
    // But the space is "locally" cartesian.
    State derivs;
    float tot = 0;
    for(i=0; i<NITER; i++) {
        float wgt = WEIGHTS[i];
        tot += wgt;
        int j;
        for(j=0; j<3; j++) {
            derivs.v[j]   += wgt*vel[i][j];  derivs.rot[j]    += wgt*rot[i][j];
            derivs.acc[j] += wgt*acc[i][j];  derivs.racc[j] += wgt*rac[i][j];
        }
    }
    float itot = 1/tot;
    for(i=0; i<3; i++) {
        derivs.v[i]   *= itot;  derivs.rot[i]    *= itot;
        derivs.acc[i] *= itot;  derivs.racc[i] *= itot;
    }

    // And finally extrapolate once more, using the averaged
    // derivatives, to the final position and orientation.  This code
    // is essentially identical to the position extrapolation step
    // inside the loop.

    float rotmat[9];
    rotMatrix(derivs.rot, _dt, rotmat);
    Math::mmul33(_s.orient, rotmat, _s.orient);
    orthonormalize(_s.orient);

    extrapolatePosition(_s.pos, derivs.v, _dt, _s.orient, 0);

    Math::set3(derivs.v, _s.v);
    Math::set3(derivs.rot, _s.rot);
    Math::set3(derivs.acc, _s.acc);
    Math::set3(derivs.racc, _s.racc);

    // Store the new state in the environment
    _env->newState(&_s);
}

void Integrator::orthonormalize(float* m)
{
    // FIXME: for now, assume the matrix is already mostly orthonormal
    // and just call it finished.  Getting the math right here is
    // important for long-term stability.
}

// Calculates a rotation matrix for a rotation specified as a
// rotation axis and angle.  Does the funky small-angle optimization.
void Integrator::rotMatrix(float* rot, float dt, float* out)
{
    // detect NaN
    if(rot[0] != rot[0])
        rot[0] = rot[1] = rot[2] = 0;

    float rotmag = Math::mag3(rot);
    if(rotmag == 0) {
	Math::unit33(out);
	return;
    }

    rotmag *= dt;

    // Do the small angle approximation
    if(rotmag < 1e-4) {
	Math::unit33(out);
	float *axis = rot;
	out[0*3+1] = -axis[2]*dt; out[0*3+2] =  axis[1]*dt;
	out[1*3+0] =  axis[2]*dt; out[1*3+2] = -axis[0]*dt;
	out[2*3+0] = -axis[1]*dt; out[2*3+1] =  axis[0]*dt;
    } else {
	float s = Math::sin(rotmag), c = Math::cos(rotmag);
	float C = 1-c;

	float xs, ys, zs, xC, yC, zC, xyC, yzC, zxC, x, y, z;
	x = rot[0]; y = rot[1]; z = rot[2];
	Math::mul3(dt/rotmag, rot, rot); // normalize

	xs = x*s;  ys = y*s;  zs = z*s;
	xC = x*C;  yC = y*C;  zC = z*C;
	xyC = x*yC; yzC = y*zC; zxC = z*xC;

	out[0] = x*xC + c;  out[1] = xyC - zs;  out[2] = zxC + ys;
	out[3] = xyC + zs;  out[4] = y*yC + c;  out[5] = yzC - xs;
	out[6] = zxC - ys;  out[7] = yzC + xs;  out[8] = z*zC + c;
    }
}

void Integrator::extrapolatePosition(double* pos, float* v, float dt,
                                     float* o1, float* o2)
{
    float local_v[3];
    Math::vmul33(o1, v, local_v);
    local_v[0] *= dt; local_v[1] *= dt; local_v[2] *= dt;

    // Convert to global coordinates and add
    float global_v[3];
    if(o2) Math::tmul33(o2, local_v, global_v);
    else   Math::tmul33(o1, local_v, global_v);

    pos[0] += global_v[0];
    pos[1] += global_v[1];
    pos[2] += global_v[2];
}

}; // namespace yasim