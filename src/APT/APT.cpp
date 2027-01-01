#include "APT.h"

APT::APT(int sampleRate_Hz, TST &tst, MSN &msn, GDC &gdc, IMU &imu, INS &ins)
    : sampleRate_Hz(sampleRate_Hz), m_TST_obj(tst), m_MSN_obj(msn), m_GDC_obj(gdc), m_IMU_obj(imu), m_INS_obj(ins), aptParams(cfg.getAptParams())
{
  dt_s = 1 / static_cast<double>(sampleRate_Hz);
}

void APT::begin()
{
  m_APT.effectorCmd[0] = aptParams.effectorOffset[0];
  m_APT.effectorCmd[1] = aptParams.effectorOffset[1];
  m_APT.effectorCmd[2] = aptParams.effectorOffset[2];
  m_APT.effectorCmd[3] = aptParams.effectorOffset[3];
}

void APT::step()
{
  if (m_MSN_obj.missionPhase_e == MSN::fcsMissionPhase::MSN_DIRECT)
  {
    evalDirect();
  }
  else
  {
    if (m_MSN_obj.missionPhase_e == MSN::fcsMissionPhase::MSN_IDLE)
    {
      _resetRollIntegral_b = true;
      _resetPitchIntegral_b = true;
      _resetYawIntegral_b = true;
    }
    else
    {
      _resetRollIntegral_b = false;
      _resetPitchIntegral_b = false;
      _resetYawIntegral_b = false;
    }
    evalRoll();
    evalPitch();
    evalYaw();
    evalSpeed();

    controlAllocation();
  }
}

void APT::evalRoll()
{
  rollMiddleLoop();
  rollInnerLoop();
}

void APT::evalPitch()
{
  pitchMiddleLoop();
  pitchInnerLoop();
}

void APT::evalYaw()
{
  yawMiddleLoop();
  yawInnerLoop();
}

void APT::evalSpeed()
{
  speedMiddleLoop();
  speedInnerLoop();
}

void APT::evalDirect()
{
  // In direct mode, APT does not modify commands; they are passed through from TST to effectors
  for (int ii = 0; ii < _nEffectors; ii++)
  {
    m_APT.effectorCmd[ii] = aptParams.directModeGain[ii] * ((static_cast<double>(m_TST_obj.m_TST.controlIn_us[ii]) - aptParams.muMin_us[ii]) / (aptParams.muMax_us[ii] - aptParams.muMin_us[ii]) * (aptParams.effectorLimitHi[ii] - aptParams.effectorLimitLo[ii]) + aptParams.effectorLimitLo[ii]);
  }

  _prevRollState_e = GDC::gdcRollMode::GRM_UNDEFINED;
  _prevPitchState_e = GDC::gdcPitchMode::GPM_UNDEFINED;
  _prevYawState_e = GDC::gdcYawMode::GYM_UNDEFINED;
}

void APT::rollMiddleLoop()
{
  if ((m_GDC_obj.m_GDC.rollMode_e != _prevRollState_e) || _resetRollIntegral_b)
  {
    // reset integrators or states if needed
    _resetRollIntegral_b = true;
  }
  else
  {
    _resetRollIntegral_b = false;
  }
  switch (m_GDC_obj.m_GDC.rollMode_e)
  {
  case GDC::gdcRollMode::GRM_ROLL:
    m_APT.pbCmd_dps = C.proportionalControl(aptParams.gains.roll.K_p, m_GDC_obj.m_GDC.rollCmd_d, m_INS_obj.m_INS.roll_d);
    break;
  case GDC::gdcRollMode::GRM_BANK:
    // implement bank angle to roll angle conversion if needed
    m_APT.pbCmd_dps = 0.0;
    break;
  case GDC::gdcRollMode::GRM_ROLLRATE:
    m_APT.pbCmd_dps = m_GDC_obj.m_GDC.rollRateCmd_dps;
    break;
  default:
    m_APT.pbCmd_dps = 0.0;
  }
  _prevRollState_e = m_GDC_obj.m_GDC.rollMode_e;
}

void APT::rollInnerLoop()
{
  _rollError = m_APT.pbCmd_dps - m_IMU_obj.m_IMU.angularRateX_dps;
  if (aptParams.integratorOff_b)
  {
    _rollIntegralError = m_APT.pbCmd_dps;
    _xiRoll = _rollIntegralError * aptParams.gains.rollRate.K_i;
    m_APT.rollEffectorCmd = _xiRoll +
                            aptParams.gains.rollRate.K_p * _rollError;
  }
  else
  {
    double rollEffectorRealized = _rollEffectorCmdPrev;
    if (m_APT.effectorOnLimit_b[0])
    {
      rollEffectorRealized = C.clamp(
          _rollEffectorCmdPrev,
          aptParams.effectorLimitLo[0],
          aptParams.effectorLimitHi[0]);
    }

    m_APT.rollEffectorCmd =
        C.proportionalIntegralAntiwindupControl(
            aptParams.gains.rollRate.K_p,
            aptParams.gains.rollRate.K_i,
            aptParams.gains.rollRate.k_antiWindup,
            _rollError, 0.0, dt_s,
            rollEffectorRealized, _rollEffectorCmdPrev,
            _xiRoll, _resetRollIntegral_b);
    _rollIntegralError = C.protectedDivide(
        _xiRoll, aptParams.gains.rollRate.K_i);
  }

  m_APT.rollIntegralError = _rollIntegralError;
  _rollEffectorCmdPrev = m_APT.rollEffectorCmd;
}

void APT::pitchMiddleLoop()
{
  if ((m_GDC_obj.m_GDC.pitchMode_e != _prevPitchState_e) || _resetPitchIntegral_b)
  {
    // reset integrators or states if needed
    _resetPitchIntegral_b = true;
  }
  else
  {
    _resetPitchIntegral_b = false;
  }

  switch (m_GDC_obj.m_GDC.pitchMode_e)
  {
  case GDC::gdcPitchMode::GPM_PITCH:
    m_APT.qbCmd_dps = C.proportionalControl(aptParams.gains.pitch.K_p, m_GDC_obj.m_GDC.pitchCmd_d, m_INS_obj.m_INS.pitch_d);
    break;
  case GDC::gdcPitchMode::GPM_FPA:
    // implement flight path angle to pitch angle conversion if needed
    m_APT.qbCmd_dps = 0.0;
    break;
  case GDC::gdcPitchMode::GPM_ACCEL:
    m_APT.qbCmd_dps = C.proportionalControl(aptParams.gains.nz.K_p, m_GDC_obj.m_GDC.nzCmd_B_fps2, m_IMU_obj.m_IMU.specificForceZ_fps2);
    break;
  case GDC::gdcPitchMode::GPM_ALTITUDE:
    // implement altitude to flight path angle conversion if needed
    m_APT.qbCmd_dps = 0.0;
    break;
  case GDC::gdcPitchMode::GPM_PITCHRATE:
    m_APT.qbCmd_dps = m_GDC_obj.m_GDC.pitchRateCmd_dps;
    break;
  default:
    m_APT.qbCmd_dps = 0.0;
  }
  _prevPitchState_e = m_GDC_obj.m_GDC.pitchMode_e;
}

void APT::pitchInnerLoop()
{
  _pitchError = m_APT.qbCmd_dps - m_IMU_obj.m_IMU.angularRateY_dps;
  if (aptParams.integratorOff_b)
  {
    _pitchIntegralError = m_APT.qbCmd_dps;
    _xiPitch = _pitchIntegralError * aptParams.gains.pitchRate.K_i;
    m_APT.pitchEffectorCmd =
        aptParams.gains.pitchRate.K_d *
        (_xiPitch - m_IMU_obj.m_IMU.angularRateY_dps);
  }
  else
  {
    double pitchEffectorRealized = _pitchEffectorCmdPrev;
    if (m_APT.effectorOnLimit_b[1])
    {
      pitchEffectorRealized = C.clamp(
          _pitchEffectorCmdPrev,
          aptParams.effectorLimitLo[1],
          aptParams.effectorLimitHi[1]);
    }

    _xiPitch = C.proportionalIntegralAntiwindupControl(
        0.0,
        aptParams.gains.pitchRate.K_i,
        aptParams.gains.pitchRate.k_antiWindup,
        _pitchError, 0.0, dt_s,
        pitchEffectorRealized, _pitchEffectorCmdPrev,
        _xiPitch, _resetPitchIntegral_b);
    _pitchIntegralError = C.protectedDivide(
        _xiPitch, aptParams.gains.pitchRate.K_i);
    m_APT.pitchEffectorCmd =
        aptParams.gains.pitchRate.K_d *
        (_xiPitch - m_IMU_obj.m_IMU.angularRateY_dps);
  }

  m_APT.pitchIntegralError = _pitchIntegralError;
  _pitchEffectorCmdPrev = m_APT.pitchEffectorCmd;
}

void APT::yawMiddleLoop()
{
  if ((m_GDC_obj.m_GDC.yawMode_e != _prevYawState_e) || _resetYawIntegral_b)
  {
    // reset integrators or states if needed
    _resetYawIntegral_b = true;
  }
  else
  {
    _resetYawIntegral_b = false;
  }

  switch (m_GDC_obj.m_GDC.yawMode_e)
  {
  case GDC::gdcYawMode::GYM_HEADING:
    m_APT.rbCmd_dps = C.proportionalControl(aptParams.gains.heading.K_p, m_GDC_obj.m_GDC.headingCmd_d, m_INS_obj.m_INS.yaw_d);
    break;
  case GDC::gdcYawMode::GYM_AZIMUTH:
    // implement azimuth to heading conversion if needed
    m_APT.rbCmd_dps = 0.0;
    break;
  case GDC::gdcYawMode::GYM_ACCEL:
    m_APT.rbCmd_dps = C.proportionalControl(aptParams.gains.ny.K_p, m_GDC_obj.m_GDC.nyCmd_B_fps2, m_IMU_obj.m_IMU.specificForceY_fps2);
    break;
  case GDC::gdcYawMode::GYM_YAWRATE:
    m_APT.rbCmd_dps = m_GDC_obj.m_GDC.yawRateCmd_dps;
    break;
  default:
    m_APT.rbCmd_dps = 0.0;
  }
  _prevYawState_e = m_GDC_obj.m_GDC.yawMode_e;
}

void APT::yawInnerLoop()
{
  _yawError = m_APT.rbCmd_dps - m_IMU_obj.m_IMU.angularRateZ_dps;
  if (aptParams.integratorOff_b)
  {
    _yawIntegralError = _yawError;
    _xiYaw = _yawIntegralError * aptParams.gains.yawRate.K_i;
    m_APT.yawEffectorCmd =
        aptParams.gains.yawRate.K_d *
        (_xiYaw - m_IMU_obj.m_IMU.angularRateZ_dps);
  }
  else
  {
    double yawEffectorRealized = _yawEffectorCmdPrev;
    if (m_APT.effectorOnLimit_b[2])
    {
      yawEffectorRealized = C.clamp(
          _yawEffectorCmdPrev,
          aptParams.effectorLimitLo[2],
          aptParams.effectorLimitHi[2]);
    }

    _xiYaw = C.proportionalIntegralAntiwindupControl(
        0.0,
        aptParams.gains.yawRate.K_i,
        aptParams.gains.yawRate.k_antiWindup,
        _yawError, 0.0, dt_s,
        yawEffectorRealized, _yawEffectorCmdPrev,
        _xiYaw, _resetYawIntegral_b);
    _yawIntegralError = C.protectedDivide(
        _xiYaw, aptParams.gains.yawRate.K_i);
    m_APT.yawEffectorCmd =
        aptParams.gains.yawRate.K_d *
        (_xiYaw - m_IMU_obj.m_IMU.angularRateZ_dps);
  }

  m_APT.yawIntegralError = _yawIntegralError;
  _yawEffectorCmdPrev = m_APT.yawEffectorCmd;
}

void APT::speedMiddleLoop()
{
}

void APT::speedInnerLoop()
{
  m_APT.axialEffectorCmd = m_GDC_obj.m_GDC.throttleCmd_pct;
  m_APT.lateralEffectorCmd = 0.0;
  m_APT.normalEffectorCmd = 0.0;
}

void APT::controlAllocation()
{
  rotationalPseudoEffector[0] = m_APT.rollEffectorCmd;
  rotationalPseudoEffector[1] = m_APT.pitchEffectorCmd;
  rotationalPseudoEffector[2] = m_APT.yawEffectorCmd;

  translationalPseudoEffector[0] = m_APT.axialEffectorCmd;
  translationalPseudoEffector[1] = m_APT.lateralEffectorCmd;
  translationalPseudoEffector[2] = m_APT.normalEffectorCmd;

  // reset effector commands
  for (int ii = 0; ii < _nEffectors; ii++)
  {
    m_APT.effectorCmd[ii] = 0.0;
  }

  for (int ii = 0; ii < _nEffectors; ii++)
  {
    for (int jj = 0; jj < _nRotationalAxes; jj++)
    {
      m_APT.effectorCmd[ii] += aptParams.mixingRatioRotational[ii][jj] * rotationalPseudoEffector[jj];
    }
  }

  for (int ii = 0; ii < _nEffectors; ii++)
  {
    for (int jj = 0; jj < _nTranslationalAxes; jj++)
    {
      m_APT.effectorCmd[ii] += aptParams.mixingRatioTranslational[ii][jj] * translationalPseudoEffector[jj];
    }
  }
}
