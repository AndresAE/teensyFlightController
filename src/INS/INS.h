#ifndef INS_H
#define INS_H

#include "../COMMON/include/cmn.hpp"
#include "../COMMON/include/transform.hpp"
#include "../COMMON/include/earth.hpp"
#include "../COMMON/include/conversions.hpp"
#include "../IMU/IMU.h"
#include "../GPS/GPS.h"

class INS
{
public:
    // Constructor
    INS(double sampleRate_Hz, IMU &imu, GPS &gps);

    double sampleRate_Hz;
    double dt_s;

    // Public methods
    void begin();
    void step();
    void updateINS();
    void initalConditions();
    void updateTransformations();
    void updateNED_rate();
    void updateFictitiousForces();
    void updateGravity();
    void updateOutput();

    struct busINS
    {
        bool INSGood_b;
        double xECEF_ft;
        double yECEF_ft;
        double zECEF_ft;
        double latG_d;
        double lon_d;
        double hae_ft;
        double vxECEF_fps;
        double vyECEF_fps;
        double vzECEF_fps;
        double vN_fps;
        double vE_fps;
        double vD_fps;
        double u_fps2;
        double v_fps2;
        double w_fps2;
        double alpha_d;
        double beta_d;
        double vTrue_fps;
        double roll_d;
        double pitch_d;
        double yaw_d;
    };

    busINS m_INS;

    IMU &m_IMU_obj;
    GPS &m_GPS_obj;

private:
    CMN C;
    common::Transform T;
    common::Conversions V;
    common::Earth E;

    CMN::matrix _ned2ecefMatrix;
    CMN::matrix _ecef2nedMatrix;
    CMN::matrix _ned2bodyMatrix;
    CMN::matrix _body2nedMatrix;
    CMN::matrix _body2ecefMatrix;
    CMN::matrix _ecef2bodyMatrix;

    CMN::matrix _vBE_G_fps = {3, 1, {0, 0, 0}};
    CMN::matrix _vBE_E_fps = {3, 1, {0, 0, 0}};
    CMN::matrix _vBE_B_fps = {3, 1, {0, 0, 0}};
    CMN::matrix _abv_ddfps = {3, 1, {0, 0, 0}};
    CMN::matrix _rBE_E_ft = {3, 1, {0, 0, 0}};
    CMN::matrix _LLA_ddft = {3, 1, {0, 0, 0}};
    CMN::matrix _fBI_B_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _fBI_G_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _g_E_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _g_G_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _aBI_G_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _aBE_G_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _aEI_G_fps2 = {3, 1, {0, 0, 0}};
    CMN::matrix _euler = {3, 1, {0, 0, 0}};
    CMN::matrix _eulerRate = {3, 1, {0, 0, 0}};
    CMN::matrix _wBI_B_rps = {3, 1, {0, 0, 0}};
    CMN::matrix _wEI_E_rps = {3, 1, {0, 0, 0}};
    CMN::matrix _wEI_G_rps = {3, 1, {0, 0, 0}};
    CMN::matrix _wGE_G_rps = {3, 1, {0, 0, 0}};
    CMN::matrix _wBG_B_rps = {3, 1, {0, 0, 0}};

    CMN::matrix _coriolis = {3, 1, {0, 0, 0}};
    CMN::matrix _transport = {3, 1, {0, 0, 0}};
    CMN::matrix _fictitious = {3, 1, {0, 0, 0}};
};

#endif // INS_H
