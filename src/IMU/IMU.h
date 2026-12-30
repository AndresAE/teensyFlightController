#ifndef IMU_H
#define IMU_H

#include "../COMMON/include/cmn.hpp"
#include "../COMMON/include/filter.hpp"
#include "../COMMON/include/transform.hpp"
#include "../COMMON/include/conversions.hpp"
#include "../COMMON/include/earth.hpp"
#include "../CFG/CFG.h"
#include "Wire.h"

class IMU
{
public:
  IMU(int sampleRate_Hz);

  int sampleRate_Hz;
  double dt_s;

  // public methods
  void begin();
  void step();
  void processStatesRaw();
  void writeRegister(uint8_t reg, uint8_t value);
  void readVector(uint8_t startReg, int16_t &xVector, int16_t &yVector, int16_t &zVector);
  void initializeRotMatrix();
  void rotateRaw();

  // enum definitions
  enum imuType
  {
    IMU_ADAFRUIT = 0,
    IMU_TEYLETEN = 1,
    IMU_MPU6050 = 2,
    IMU_MPU9250 = 3
  };

  // bus definitions
  struct busIMU
  {
    double angularRateX_dps;
    double angularRateY_dps;
    double angularRateZ_dps;
    double specificForceX_fps2;
    double specificForceY_fps2;
    double specificForceZ_fps2;
  };

  busIMU m_StatesRaw = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  busIMU m_IMU = m_StatesRaw;

private:
  CMN C;
  common::Transform T;
  common::Conversions V;
  common::Earth E;
  CFG cfg;

  const CFG::imuParams &imuParams = cfg.getImuParams();

  Filter _filterAx;
  Filter _filterAy;
  Filter _filterAz;
  Filter _filterGx;
  Filter _filterGy;
  Filter _filterGz;

  int16_t _ax0, _ay0, _az0;
  int16_t _gx0, _gy0, _gz0;

  int16_t _axRaw, _ayRaw, _azRaw;
  int16_t _gxRaw, _gyRaw, _gzRaw;

  double _axPrev_fps2 = 0.0, _ayPrev_fps2 = 0.0, _azPrev_fps2 = 0.0;

  double _cX, _sX, _cY, _sY, _cZ, _sZ;

  int8_t BNO055_ADDRESS = 0x29; // 0x28;
  int8_t BNO055_OPR_MODE = 0x3D;
  int8_t BNO055_PWR_MODE = 0x3E;
  int8_t BNO055_PAGE_ID = 0x07;
  int8_t BNO055_ACCEL_DATA_X_LSB = 0x08;
  int8_t BNO055_GYRO_DATA_X_LSB = 0x14;
};

#endif // IMU_H
