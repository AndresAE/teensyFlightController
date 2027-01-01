#include "AFC.h"

AFC::AFC(APT &apt)
    : m_APT_obj(apt), aptParams(cfg.getAptParams())
{
}

void AFC::begin()
{
  mapServos();

  for (int ii = 0; ii < CFG::aptParams::nEffector; ++ii)
  {
    _servos[ii].attach(aptParams.effectorPins[ii]);
    const int initialPulse_us = static_cast<int>(
        (_servoCmd[ii] / aptParams.servoRange_d[ii]) *
            (aptParams.muMax_us[ii] - aptParams.muMin_us[ii]) +
        aptParams.muMin_us[ii]);
    _servos[ii].writeMicroseconds(initialPulse_us);
  }
}

void AFC::step()
{
  mapServos();
  setEffectors();
}

void AFC::mapServos()
{
  for (int ii = 0; ii < CFG::aptParams::nEffector; ++ii)
  {
    _servoCmd[ii] = C.interpolate(aptParams.servoMappingBreakpoints,
                                  aptParams.servoMappingTable,
                                  m_APT_obj.m_APT.effectorCmd[ii], ii);
  }
}

void AFC::setEffectors()
{
  for (int ii = 0; ii < CFG::aptParams::nEffector; ++ii)
  {
    const int pulse_us = static_cast<int>(
        (_servoCmd[ii] / aptParams.servoRange_d[ii]) *
            (aptParams.muMax_us[ii] - aptParams.muMin_us[ii]) +
        aptParams.muMin_us[ii]);
    _servos[ii].writeMicroseconds(pulse_us);
  }
}