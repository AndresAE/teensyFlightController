#ifndef NAV_H
#define NAV_H

#include "../COMMON/include/cmn.hpp"
#include "../COMMON/include/transform.hpp"
#include "../COMMON/include/earth.hpp"
#include "../COMMON/include/conversions.hpp"
#include "../IMU/IMU.h"
#include "../GPS/GPS.h"
#include "../INS/INS.h"

class NAV
{
public:
    // Constructor
    NAV(double sampleRate_Hz, IMU &imu, GPS &gps, INS &ins);

    double sampleRate_Hz;
    double dt_s;
    double initialCovariance = 1000.0;
    double processNoise = 1.0;
    double measurementNoise = 5.0;

    // Public methods
    void begin();
    void step();
    void predictState();
    void updateState();

    IMU &m_IMU_obj;
    GPS &m_GPS_obj;
    INS &m_INS_obj;

private:
    CMN C;
    common::Transform T;
    common::Conversions V;
    common::Earth E;

    CMN::matrix _Pmat;
    CMN::matrix _Q;
    CMN::matrix _R;
    CMN::matrix _Bmat;
    CMN::matrix _F;
    CMN::matrix _H;
    CMN::matrix _I;
    CMN::matrix _K;
    CMN::matrix _Xmat;
    CMN::matrix _Umat;
    CMN::matrix _Z;

    long _lastGpsTime_s = 0;
};

#endif // NAV_H
