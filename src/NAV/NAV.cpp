#include "NAV.h"

NAV::NAV(double sampleRate_Hz, IMU &imu, GPS &gps, INS &ins) : sampleRate_Hz(sampleRate_Hz), m_IMU_obj(imu), m_GPS_obj(gps), m_INS_obj(ins)
{
    dt_s = 1.0 / sampleRate_Hz;
}

void NAV::begin()
{
}

void NAV::step()
{
}

void NAV::predictState()
{
}

void NAV::updateState()
{
}
