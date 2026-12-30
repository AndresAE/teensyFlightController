#ifndef TST_H
#define TST_H

#include "../CFG/CFG.h"
#include "modes.hpp"
#include "Wire.h"

class TST
{
public:
  TST(int sampleRate_Hz);

  int sampleRate_Hz;
  double dt_s;

  // public methods
  void begin();
  void step();
  void getControlInputs();
  void processControlInputs();
  void assignChannels();

  struct busTST
  {
    int controlIn_us[5];
    double controlInRaw[5];
    double controlIn[5];
    double rollCmd_d;
    double rollRateCmd_dps;
    double bankCmd_d;
    double pitchCmd_d;
    double pitchRateCmd_dps;
    double fpaCmd_d;
    double fpaRateCmd_dps;
    double nzCmd_B_fps2;
    double altitudeCmd_ft;
    double altitudeRateCmd_fps;
    double headingCmd_d;
    double yawRateCmd_dps;
    double azimuthCmd_d;
    double azimuthRateCmd_dps;
    double betaCmd_d;
    double betaRateCmd_dps;
    double nyCmd_B_fps2;
    double crossTrackCmd_ft;
    double crossTrackRateCmd_fps;
    double throttleCmd_pct;
    double speedCmd_fps;
    double machCmd;
    double qbarCmd_psf;
    bool directMode_b = false;
  };

  busTST m_TST;

private:
  CMN C;
  CFG cfg;

  unsigned long _pw;
  unsigned long _now;
  unsigned long _timeout_us;
  unsigned long _lastUpdate;

  CFG::tstParams tstParams = cfg.getTstParams();

  int _nChannels = 0;
};

#endif // TST_H
