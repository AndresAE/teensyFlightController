#pragma once

enum rollModeEnum
{
    rollCmd = 0,
    rollRateCmd = 1,
    bankCmd = 2,
};

enum pitchModeEnum
{
    pitchCmd = 0,
    pitchRateCmd = 1,
    fpaCmd = 2,
    fpaRateCmd = 3,
    nzCmd = 4,
    altitudeCmd = 5,
    altitudeRateCmd = 6,
};

enum yawModeEnum
{
    headingCmd = 0,
    yawRateCmd = 1,
    azimuthCmd = 2,
    azimuthRateCmd = 3,
    betaCmd = 4,
    betaRateCmd = 5,
    nyCmd = 6,
    crossTrackCmd = 7,
    crossTrackRateCmd = 8,
};

enum velocityModeEnum
{
    throttleCmd = 0,
    speedCmd = 1,
    machCmd = 2,
    qbarCmd = 3,
};
