#include "INS.h"

INS::INS(double sampleRate_Hz, IMU &imu, GPS &gps) : sampleRate_Hz(sampleRate_Hz), m_IMU_obj(imu), m_GPS_obj(gps)
{
    dt_s = 1.0 / sampleRate_Hz;
}

void INS::begin()
{
    // constants
    _wEI_E_rps.m[2][0] = E.WE_rps;

    // initial conditions
    m_INS.INSGood_b = false;
}

void INS::step()
{
    if (m_GPS_obj.gpsGood_b && !m_INS.INSGood_b)
    {
        initalConditions();
        m_INS.INSGood_b = true;
    }
    if (m_INS.INSGood_b)
    {
        updateINS();
    }
}

void INS::updateINS()
{
    // update IMU
    _fBI_B_fps2.m[0][0] = m_IMU_obj.m_IMU.specificForceX_fps2; // + delta
    _fBI_B_fps2.m[1][0] = m_IMU_obj.m_IMU.specificForceY_fps2; // + delta
    _fBI_B_fps2.m[2][0] = m_IMU_obj.m_IMU.specificForceZ_fps2; // + delta

    _wBI_B_rps.m[0][0] = m_IMU_obj.m_IMU.angularRateX_dps; // + delta
    _wBI_B_rps.m[1][0] = m_IMU_obj.m_IMU.angularRateY_dps; // + delta
    _wBI_B_rps.m[2][0] = m_IMU_obj.m_IMU.angularRateZ_dps; // + delta

    // process
    _fBI_G_fps2 = C.matrixMultiply(_body2nedMatrix, _fBI_B_fps2);
    _aBI_G_fps2 = C.matrixAdd(_fBI_G_fps2, _g_G_fps2);
    _aBE_G_fps2 = C.matrixAdd(_aBI_G_fps2, _aEI_G_fps2, true);

    _vBE_G_fps.m[0][0] += _aBE_G_fps2.m[0][0] * dt_s; // + delta
    _vBE_G_fps.m[1][0] += _aBE_G_fps2.m[1][0] * dt_s; // + delta
    _vBE_G_fps.m[2][0] += _aBE_G_fps2.m[2][0] * dt_s; // + delta

    _vBE_E_fps = C.matrixMultiply(_ned2ecefMatrix, _vBE_G_fps);
    _vBE_B_fps = C.matrixMultiply(_ecef2bodyMatrix, _vBE_E_fps);
    _abv_ddfps = T.bodyVelocity2alphaBetaVtrue(_abv_ddfps, _vBE_B_fps);

    _rBE_E_ft.m[0][0] += _vBE_E_fps.m[0][0] * dt_s; // + delta
    _rBE_E_ft.m[1][0] += _vBE_E_fps.m[1][0] * dt_s; // + delta
    _rBE_E_ft.m[2][0] += _vBE_E_fps.m[2][0] * dt_s; // + delta

    _LLA_ddft = E.ecef2lla(_rBE_E_ft);

    _wEI_G_rps = C.matrixMultiply(_ecef2nedMatrix, _wEI_E_rps);
    _wBG_B_rps = C.matrixAdd(_wBI_B_rps, C.matrixMultiply(_ned2bodyMatrix, C.matrixAdd(_wGE_G_rps, _wEI_G_rps)), true);

    _eulerRate = T.bodyRate2eulerRate(_eulerRate, _euler, _wBG_B_rps);

    _euler.m[0][0] += _eulerRate.m[0][0] * dt_s; // + delta
    _euler.m[1][0] += _eulerRate.m[1][0] * dt_s; // + delta
    _euler.m[2][0] += _eulerRate.m[2][0] * dt_s; // + delta

    updateTransformations();
    updateOutput();
}

void INS::initalConditions()
{
    _LLA_ddft.m[0][0] = m_GPS_obj.m_LLA.latG_d;
    _LLA_ddft.m[1][0] = m_GPS_obj.m_LLA.lon_d;
    _LLA_ddft.m[2][0] = m_GPS_obj.m_LLA.hae_ft;

    _rBE_E_ft = E.lla2ecef(_LLA_ddft);
    _ecef2nedMatrix = T.getEcef2ned(_ecef2nedMatrix, _LLA_ddft.m[0][0], _LLA_ddft.m[1][0]);

    _vBE_E_fps.m[0][0] = m_GPS_obj.m_vECEF.x_fps;
    _vBE_E_fps.m[1][0] = m_GPS_obj.m_vECEF.y_fps;
    _vBE_E_fps.m[2][0] = m_GPS_obj.m_vECEF.z_fps;
    _vBE_G_fps = C.matrixMultiply(_ecef2nedMatrix, _vBE_E_fps);

    // _euler
    _euler.m[1][0] = V.rad2deg(C.asin(C.clamp(m_IMU_obj.m_IMU.specificForceX_fps2 / common::Earth::GRAVITY_fps2, -1.0, 1.0)));
    const double pitchCosine = C.cos(V.deg2rad(_euler.m[1][0]));
    _euler.m[0][0] = V.rad2deg(C.asin(C.clamp(-m_IMU_obj.m_IMU.specificForceY_fps2 / (common::Earth::GRAVITY_fps2 * pitchCosine), -1.0, 1.0)));
    _euler.m[2][0] = V.rad2deg(C.atan2(_vBE_G_fps.m[1][0], _vBE_G_fps.m[0][0]));

    updateGravity();
    updateTransformations();
    updateOutput();
}

void INS::updateTransformations()
{
    _ned2bodyMatrix = T.getNed2body(_ned2bodyMatrix, _euler.m[0][0], _euler.m[1][0], _euler.m[2][0]);
    _body2nedMatrix = C.matrixTranspose(_ned2bodyMatrix);
    _body2ecefMatrix = T.getBody2ecef(_body2ecefMatrix, _LLA_ddft.m[0][0], _LLA_ddft.m[1][0], _euler.m[0][0], _euler.m[1][0], _euler.m[2][0]);
    _ecef2bodyMatrix = C.matrixTranspose(_body2ecefMatrix);
    _ned2ecefMatrix = T.getNed2ecef(_ned2ecefMatrix, _LLA_ddft.m[0][0], _LLA_ddft.m[1][0]);
    _ecef2nedMatrix = C.matrixTranspose(_ned2ecefMatrix);
}

void INS::updateNED_rate()
{
    _wGE_G_rps.m[0][0] = _vBE_G_fps.m[1][0] / (E.primeVerticalRadiusOfCurvature(_LLA_ddft.m[0][0]) + _LLA_ddft.m[2][0]) * C.cos(V.deg2rad(_LLA_ddft.m[0][0]));
    _wGE_G_rps.m[1][0] = -_vBE_G_fps.m[0][0] / (E.meridionalRadiusOfCurvature(_LLA_ddft.m[0][0]) + _LLA_ddft.m[2][0]);
    _wGE_G_rps.m[2][0] = -_vBE_G_fps.m[1][0] * C.tan(V.deg2rad(_LLA_ddft.m[0][0])) / (E.primeVerticalRadiusOfCurvature(_LLA_ddft.m[0][0]) + _LLA_ddft.m[2][0]) * C.cos(V.deg2rad(_LLA_ddft.m[0][0]));
}

void INS::updateFictitiousForces()
{
    _coriolis = C.matrixCrossProduct(_wEI_G_rps, C.matrixCrossProduct(_wEI_G_rps, C.matrixMultiply(_ecef2nedMatrix, _rBE_E_ft)));
    _transport = C.matrixCrossProduct(C.matrixAdd(_wGE_G_rps, C.matrixAdd(_wEI_G_rps, _wEI_G_rps)), _vBE_G_fps);
    _fictitious = C.matrixAdd(_transport, _coriolis);
    _aEI_G_fps2.m[0][0] = _fictitious.m[0][0];
    _aEI_G_fps2.m[1][0] = _fictitious.m[1][0];
    _aEI_G_fps2.m[2][0] = _fictitious.m[2][0];
}

void INS::updateGravity()
{
    _g_E_fps2 = E.accelerationDueToGravity(_rBE_E_ft);
    _g_G_fps2 = C.matrixMultiply(_ecef2nedMatrix, _g_E_fps2);
}

void INS::updateOutput()
{
    m_INS.xECEF_ft = _rBE_E_ft.m[0][0];
    m_INS.yECEF_ft = _rBE_E_ft.m[1][0];
    m_INS.zECEF_ft = _rBE_E_ft.m[2][0];
    m_INS.latG_d = _LLA_ddft.m[0][0];
    m_INS.lon_d = _LLA_ddft.m[1][0];
    m_INS.hae_ft = _LLA_ddft.m[2][0];
    m_INS.vxECEF_fps = _vBE_E_fps.m[0][0];
    m_INS.vyECEF_fps = _vBE_E_fps.m[1][0];
    m_INS.vzECEF_fps = _vBE_E_fps.m[2][0];
    m_INS.vN_fps = _vBE_G_fps.m[0][0];
    m_INS.vE_fps = _vBE_G_fps.m[1][0];
    m_INS.vD_fps = _vBE_G_fps.m[2][0];
    m_INS.u_fps2 = _vBE_B_fps.m[0][0];
    m_INS.v_fps2 = _vBE_B_fps.m[1][0];
    m_INS.w_fps2 = _vBE_B_fps.m[2][0];
    m_INS.alpha_d = _abv_ddfps.m[0][0];
    m_INS.beta_d = _abv_ddfps.m[1][0];
    m_INS.vTrue_fps = _abv_ddfps.m[2][0];
    m_INS.roll_d = _euler.m[0][0];
    m_INS.pitch_d = _euler.m[1][0];
    m_INS.yaw_d = _euler.m[2][0];
}