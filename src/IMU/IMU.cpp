#include "IMU.h"

namespace
{
  void configureLowPass(Filter &filter, double cutoff_Hz, double initialValue)
  {
    const double cutoff_radps =
        2.0 * common::Conversions::_PI * cutoff_Hz;
    filter.num[0] = cutoff_radps;
    filter.den[0] = cutoff_radps;
    filter.den[1] = 1.0;
    filter.init();
    filter.resetHist(initialValue);
  }

}

IMU::IMU(int sampleRate_Hz, double yaw0_d)
    : sampleRate_Hz(sampleRate_Hz), yaw0_d(yaw0_d),
      imuParams(cfg.getImuParams()),
      _filterAx(sampleRate_Hz), _filterAy(sampleRate_Hz), _filterAz(sampleRate_Hz),
      _filterGx(sampleRate_Hz), _filterGy(sampleRate_Hz), _filterGz(sampleRate_Hz)
{
  dt_s = 1 / static_cast<double>(sampleRate_Hz);
}

void IMU::begin()
{
  Wire1.begin();
  writeRegister(BNO055_OPR_MODE, 0x00); // Config mode
  writeRegister(BNO055_PWR_MODE, 0x00); // Normal power
  writeRegister(BNO055_PAGE_ID, 0x00);  // Page 0
  writeRegister(BNO055_OPR_MODE, 0x08); // IMUPLUS mode
  configureLowPass(_filterAx, imuParams.cutoffAx_Hz, 0.0);
  configureLowPass(_filterAy, imuParams.cutoffAy_Hz, 0.0);
  configureLowPass(_filterAz, imuParams.cutoffAz_Hz, 0.0);
  configureLowPass(_filterGx, imuParams.cutoffGx_Hz, 0.0);
  configureLowPass(_filterGy, imuParams.cutoffGy_Hz, 0.0);
  configureLowPass(_filterGz, imuParams.cutoffGz_Hz, 0.0);

  initializeRotMatrix();

  delay(imuParams.boot_time_ms);
  _accelMagnitudeScaling =
      imuParams.accel_LSB * V.m2ft(1.0);

  // initialize
  for (int ii = 0; ii < imuParams.nInit; ii++)
  {
    processStatesRaw();

    _axPrev_fps2 += m_StatesRaw.specificForceX_fps2;
    _ayPrev_fps2 += m_StatesRaw.specificForceY_fps2;
    _azPrev_fps2 += m_StatesRaw.specificForceZ_fps2;

    _gyroX_offsetSum_dps += m_StatesRaw.angularRateX_dps;
    _gyroY_offsetSum_dps += m_StatesRaw.angularRateY_dps;
    _gyroZ_offsetSum_dps += m_StatesRaw.angularRateZ_dps;

    // roll and angle
    _tmpPitch_d = V.rad2deg(C.asin(C.clamp(
        m_StatesRaw.specificForceX_fps2 / common::Earth::GRAVITY_fps2,
        -1.0, 1.0)));
    m_Euler.pitch_d += _tmpPitch_d;
    const double pitchCosine = C.cos(V.deg2rad(_tmpPitch_d));
    m_Euler.roll_d += V.rad2deg(C.asin(C.clamp(
        -m_StatesRaw.specificForceY_fps2 /
            (common::Earth::GRAVITY_fps2 * pitchCosine),
        -1.0, 1.0)));

    // acceleration magnitude scaling
    _accelMagnitudeScalingSum += common::Earth::GRAVITY_fps2 / C.norm(
        m_StatesRaw.specificForceX_fps2, m_StatesRaw.specificForceY_fps2,
        m_StatesRaw.specificForceZ_fps2);
  };

  m_Euler.pitch_d = m_Euler.pitch_d / static_cast<double>(imuParams.nInit);
  m_Euler.roll_d = m_Euler.roll_d / static_cast<double>(imuParams.nInit);
  _gyroX_offset_dps = -_gyroX_offsetSum_dps / static_cast<double>(imuParams.nInit);
  _gyroY_offset_dps = -_gyroY_offsetSum_dps / static_cast<double>(imuParams.nInit);
  _gyroZ_offset_dps = -_gyroZ_offsetSum_dps / static_cast<double>(imuParams.nInit);
  _accelMagnitudeScaling = imuParams.accel_LSB *
                           V.m2ft(1.0) *
                           _accelMagnitudeScalingSum /
                           static_cast<double>(imuParams.nInit);
  _axPrev_fps2 = _accelMagnitudeScaling * _axPrev_fps2 / static_cast<double>(imuParams.nInit);
  _ayPrev_fps2 = _accelMagnitudeScaling * _ayPrev_fps2 / static_cast<double>(imuParams.nInit);
  _azPrev_fps2 = _accelMagnitudeScaling * _azPrev_fps2 / static_cast<double>(imuParams.nInit);
  _filterAx.resetHist(_axPrev_fps2);
  _filterAy.resetHist(_ayPrev_fps2);
  _filterAz.resetHist(_azPrev_fps2);
  m_States = m_StatesRaw;
  m_IMU = {m_States, m_Euler};
}

void IMU::step()
{
  processStatesRaw();

  // filtering
  m_States.angularRateX_dps = _filterGx.step(m_StatesRaw.angularRateX_dps);
  m_States.angularRateY_dps = _filterGy.step(m_StatesRaw.angularRateY_dps);
  m_States.angularRateZ_dps = _filterGz.step(m_StatesRaw.angularRateZ_dps);
  m_States.specificForceX_fps2 = _filterAx.step(m_StatesRaw.specificForceX_fps2);
  m_States.specificForceY_fps2 = _filterAy.step(m_StatesRaw.specificForceY_fps2);
  m_States.specificForceZ_fps2 = _filterAz.step(m_StatesRaw.specificForceZ_fps2);

  // euler angle integration
  // precompute trig to avoid repeated calls
  _roll_r = V.deg2rad(m_Euler.roll_d);
  _pitch_r = V.deg2rad(m_Euler.pitch_d);
  _sinR = C.sin(_roll_r);
  _cosR = C.cos(_roll_r);
  _cosP = C.cos(_pitch_r);
  _tanP = C.tan(_pitch_r);
  _secP = (_cosP == 0.0) ? 0.0 : 1.0 / _cosP;

  m_eulerRate.phiDot_dps = m_States.angularRateX_dps + _sinR * _tanP * m_States.angularRateY_dps + _cosR * _tanP * m_States.angularRateZ_dps;
  m_eulerRate.thetaDot_dps = _cosR * m_States.angularRateY_dps - _sinR * m_States.angularRateZ_dps;
  m_eulerRate.psiDot_dps = (_sinR * _secP) * m_States.angularRateY_dps + (_cosR * _secP) * m_States.angularRateZ_dps;
  m_Euler.roll_d = C.tustinIntegral(m_eulerRate.phiDot_dps,
                                    m_eulerRatePrev.phiDot_dps,
                                    m_Euler.roll_d, dt_s);
  m_Euler.pitch_d = C.tustinIntegral(m_eulerRate.thetaDot_dps,
                                     m_eulerRatePrev.thetaDot_dps,
                                     m_Euler.pitch_d, dt_s);
  m_Euler.yaw_d = C.tustinIntegral(m_eulerRate.psiDot_dps,
                                   m_eulerRatePrev.psiDot_dps,
                                   m_Euler.yaw_d, dt_s);
  m_eulerRatePrev = m_eulerRate;

  m_IMU = {m_States, m_Euler};

}

void IMU::processStatesRaw()
{
  readVector(BNO055_ACCEL_DATA_X_LSB, _axRaw, _ayRaw, _azRaw);
  readVector(BNO055_GYRO_DATA_X_LSB, _gxRaw, _gyRaw, _gzRaw);
  rotateRaw();

  m_StatesRaw = {
      _gxRaw * imuParams.gyro_LSB + _gyroX_offset_dps,
      _gyRaw * imuParams.gyro_LSB + _gyroY_offset_dps,
      _gzRaw * imuParams.gyro_LSB + _gyroZ_offset_dps,
      _axRaw * _accelMagnitudeScaling,
      _ayRaw * _accelMagnitudeScaling,
      _azRaw * _accelMagnitudeScaling};
}

void IMU::rotateRaw()
{
  // use temporaries to avoid in-place overwrites
  _ax0 = _axRaw;
  _ay0 = _ayRaw;
  _az0 = _azRaw;

  _axRaw = (_cZ * _cY) * _ax0 + (_sZ * _cY) * _ay0 - (_sY)*_az0;
  _ayRaw = (_cZ * _sY * _sX - _sZ * _cX) * _ax0 + (_sZ * _sY * _sX + _cZ * _cX) * _ay0 + (_cY * _sX) * _az0;
  _azRaw = (_cZ * _sY * _cX - _sZ * _sX) * _ax0 + (_sZ * _sY * _cX - _cZ * _sX) * _ay0 + (_cY * _cX) * _az0;

  _gx0 = _gxRaw;
  _gy0 = _gyRaw;
  _gz0 = _gzRaw;

  _gxRaw = (_cZ * _cY) * _gx0 + (_sZ * _cY) * _gy0 - (_sY)*_gz0;
  _gyRaw = (_cZ * _sY * _sX - _sZ * _cX) * _gx0 + (_sZ * _sY * _sX + _cZ * _cX) * _gy0 + (_cY * _sX) * _gz0;
  _gzRaw = (_cZ * _sY * _cX - _sZ * _sX) * _gx0 + (_sZ * _sY * _cX - _cZ * _sX) * _gy0 + (_cY * _cX) * _gz0;
}

void IMU::initializeRotMatrix()
{
  _cX = C.cos(V.deg2rad(imuParams.xRot_d));
  _sX = C.sin(V.deg2rad(imuParams.xRot_d));
  _cY = C.cos(V.deg2rad(imuParams.yRot_d));
  _sY = C.sin(V.deg2rad(imuParams.yRot_d));
  _cZ = C.cos(V.deg2rad(imuParams.zRot_d));
  _sZ = C.sin(V.deg2rad(imuParams.zRot_d));
}

void IMU::writeRegister(uint8_t reg, uint8_t value)
{
  Wire1.beginTransmission(BNO055_ADDRESS);
  Wire1.write(reg);
  Wire1.write(value);
  Wire1.endTransmission();
}

void IMU::readVector(uint8_t startReg, int16_t &xVector, int16_t &yVector, int16_t &zVector)
{
  Wire1.beginTransmission(BNO055_ADDRESS);
  Wire1.write(startReg);
  Wire1.endTransmission();
  Wire1.requestFrom(BNO055_ADDRESS, 6);
  xVector = Wire1.read() | (Wire1.read() << 8);
  yVector = Wire1.read() | (Wire1.read() << 8);
  zVector = Wire1.read() | (Wire1.read() << 8);
}
