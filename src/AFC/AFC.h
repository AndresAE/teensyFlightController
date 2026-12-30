#ifndef AFC_H
#define AFC_H

#include <Servo.h>
#include "../COMMON/include/cmn.hpp"
#include "../APT/APT.h"
#include "../CFG/CFG.h"

class AFC
{
public:
  explicit AFC(APT &apt);

  void begin();
  void step();

private:
  APT &m_APT_obj;
  CMN C;
  CFG cfg;
  const CFG::aptParams &aptParams;

  double _servoCmd[CFG::aptParams::nEffector];
  Servo _servos[CFG::aptParams::nEffector];

  void applyLimits();
  void mapServos();
  void setEffectors();
};

#endif // AFC_H