#ifndef MSN_H
#define MSN_H

#include <Arduino.h>
#include "../COMMON/include/cmn.hpp"
#include "../COMMON/include/transform.hpp"
#include "../COMMON/include/earth.hpp"
#include "../TST/TST.h"
#include "../IMU/IMU.h"
#include "../CFG/CFG.h"
#include "Wire.h"

class MSN
{
public:
    MSN(int sampleRate_Hz, TST &tst, IMU &imu);

    enum fcsMissionPhase
    {
        MSN_IDLE = 0,
        MSN_TAKEOFF = 1,
        MSN_CRUISE = 2,
        MSN_LAND = 3,
        MSN_DIRECT = 4
    };

    fcsMissionPhase missionPhase_e = MSN_IDLE;

    int sampleRate_Hz;
    double dt_s;

    // public methods
    void begin();
    void step();
    void missionManager();
    void evaluateTakeoff();
    void evaluateCruise();
    void evaluateLanding();
    void evaluateIdle();
    void evaluateDirect();

    // attachBus removed: MSN holds reference to IMU object
    TST &m_TST_obj;
    IMU &m_IMU_obj;

private:
    CFG cfg;
    const CFG::msnParams &msnParams = cfg.getMsnParams();
    int _nxTakeoffDebounceCount = 0;
    bool _busAttached_b = false;
    fcsMissionPhase _missionPhasePredirect_e = MSN_IDLE;
    fcsMissionPhase _missionPhasePrev_e = MSN_IDLE;
};

#endif // MSN_H
