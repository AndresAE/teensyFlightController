#include "TM.h"

char buf[32];

void printStatus(Stream &serialPort, int now_ms, int endTime_ms, TST &tst, MSN &msn, IMU &imu, GPS &gps, INS &ins, GDC &gdc, APT &apt)
{
    // print status to serial port (grouped to reduce calls)

    // time block
    {
        String s;
        s.reserve(160);
        s += "time: met_s=";
        s += String(now_ms / 1000.0);
        s += ", steptime_ms=";
        s += String(endTime_ms - now_ms);
        serialPort.println(s);
    }

    // msn block
    serialPort.print("msn: phase=");
    serialPort.println(msn.missionPhase_e);

    // tst block
    {
        String s;
        s.reserve(160);
        s += "tst: control_1_In=";
        s += String(tst.m_TST.controlIn[0]);
        s += ", control_2_In=";
        s += String(tst.m_TST.controlIn[1]);
        s += ", control_3_In=";
        s += String(tst.m_TST.controlIn[2]);
        s += ", control_4_In=";
        s += String(tst.m_TST.controlIn[3]);
        s += ", control_5_In=";
        s += String(tst.m_TST.controlIn[4]);
        serialPort.println(s);
    }

    // imu block
    {
        String s;
        s.reserve(160);
        s += "imu: ax_fps2=";
        s += String(imu.m_IMU.specificForceX_fps2);
        s += ", ay_fps2=";
        s += String(imu.m_IMU.specificForceY_fps2);
        s += ", az_fps2=";
        s += String(imu.m_IMU.specificForceZ_fps2);
        s += ", gx_dps=";
        s += String(imu.m_IMU.angularRateX_dps);
        s += ", gy_dps=";
        s += String(imu.m_IMU.angularRateY_dps);
        s += ", gz_dps=";
        s += String(imu.m_IMU.angularRateZ_dps);
        s += ", roll_d=";
        s += String(ins.m_INS.roll_d);
        s += ", pitch_d=";
        s += String(ins.m_INS.pitch_d);
        s += ", yaw_d=";
        s += String(ins.m_INS.yaw_d);
        serialPort.println(s);
    }

    // gps block
    {
        String s;
        s.reserve(240);
        s += "gps: timeStamp_s=";
        s += String(gps.m_GPS.timeStamp_s);
        s += ", latG_d=";
        snprintf(buf, sizeof(buf), "%.10g", gps.m_GPS.lla_ddft.latG_d);
        s += buf;
        s += ", lon_d=";
        snprintf(buf, sizeof(buf), "%.10g", gps.m_GPS.lla_ddft.lon_d);
        s += buf;
        s += ", HAE_ft=";
        snprintf(buf, sizeof(buf), "%.10g", gps.m_GPS.lla_ddft.hae_ft);
        s += buf;
        s += ", ECEF_X=";
        s += String(gps.m_ECEF.x_ft);
        s += ", ECEF_Y=";
        s += String(gps.m_ECEF.y_ft);
        s += ", ECEF_Z=";
        s += String(gps.m_ECEF.z_ft);
        s += ", vECEF_X_fps=";
        s += String(gps.m_vECEF.x_fps);
        s += ", vECEF_Y_fps=";
        s += String(gps.m_vECEF.y_fps);
        s += ", vECEF_Z_fps=";
        s += String(gps.m_vECEF.z_fps);
        s += ", fixQual=";
        s += String(gps.m_GPS.fixQuality);
        s += ", nSat=";
        s += String(gps.m_GPS.nSatellites);
        s += ", HDOP=";
        s += String(gps.m_GPS.hdop);
        serialPort.println(s);
    }

    // ins block
    {
        String s;
        s.reserve(160);
        s += "ins: uB_fps=";
        s += String(ins.m_INS.u_fps2);
        s += ", vB_fps=";
        s += String(ins.m_INS.v_fps2);
        s += ", wB_fps=";
        s += String(ins.m_INS.w_fps2);
        serialPort.println(s);
    }

    // gdc block
    {
        String s;
        s.reserve(80);
        s += "gdc: pbCmd_dps=";
        s += String(gdc.m_GDC.rollRateCmd_dps);
        s += ", nyCmd_B_fps2=";
        s += String(gdc.m_GDC.nyCmd_B_fps2);
        s += ", nzCmd_B_fps2=";
        s += String(gdc.m_GDC.nzCmd_B_fps2);
        s += ", throttleCmd_pct=";
        s += String(gdc.m_GDC.throttleCmd_pct);
        serialPort.println(s);
    }

    // apt effector block
    {
        String s;
        s.reserve(160);
        s += "apt: ";
        const int nEff = static_cast<int>(sizeof(apt.m_APT.effectorCmd) / sizeof(apt.m_APT.effectorCmd[0]));
        for (int ii = 0; ii < nEff; ii++)
        {
            s += "effector";
            s += String(ii);
            s += "_cmd:";
            s += String(apt.m_APT.effectorCmd[ii]);
            if (ii < nEff - 1)
                s += ", ";
        }
        serialPort.println(s);
    }
    // apt saturation block
    {
        String s;
        s.reserve(160);
        s += "aptSat: ";
        const int nEff = static_cast<int>(sizeof(apt.m_APT.effectorCmd) / sizeof(apt.m_APT.effectorCmd[0]));
        for (int ii = 0; ii < nEff; ii++)
        {
            s += "effectorSat: ";
            s += String(ii);
            s += String(apt.m_APT.effectorOnLimit_b[ii]);
            if (ii < nEff - 1)
                s += ", ";
        }
        serialPort.println(s);
    }

    // apt inner loop block
    {
        String s;
        s.reserve(80);
        s += "aptIL: rollIL=";
        s += String(apt.m_APT.pbCmd_dps);
        s += ", pitchIL=";
        s += String(apt.m_APT.qbCmd_dps);
        s += ", yawIL=";
        s += String(apt.m_APT.rbCmd_dps);
        serialPort.println(s);
    }

    // apt integral block
    {
        String s;
        s.reserve(80);
        s += "aptInt: rollInt=";
        s += String(apt.m_APT.rollIntegralError);
        s += ", pitchInt=";
        s += String(apt.m_APT.pitchIntegralError);
        s += ", yawInt=";
        s += String(apt.m_APT.yawIntegralError);
        serialPort.println(s);
    }
}

void printStatusRaw(Stream &serialPort, int now_ms, int endTime_ms, TST &tst, MSN &msn, IMU &imu, GPS &gps, INS &ins, GDC &gdc, APT &apt)
{
    busTM tmOut;
    tmOut.header = 0xABCD;
    tmOut.crc = 0;
    tmOut.timeTM.met_s = now_ms / 1000.0;
    tmOut.timeTM.stp_ms = (endTime_ms - now_ms);
    tmOut.msnTM.phs = static_cast<int8_t>(msn.missionPhase_e);
    tmOut.imuTM.ax_fps2 = imu.m_IMU.specificForceX_fps2;
    tmOut.imuTM.ay_fps2 = imu.m_IMU.specificForceY_fps2;
    tmOut.imuTM.az_fps2 = imu.m_IMU.specificForceZ_fps2;
    tmOut.imuTM.gx_dps = imu.m_IMU.angularRateX_dps;
    tmOut.imuTM.gy_dps = imu.m_IMU.angularRateY_dps;
    tmOut.imuTM.gz_dps = imu.m_IMU.angularRateZ_dps;
    tmOut.imuTM.roll_d = ins.m_INS.roll_d;
    tmOut.imuTM.pitch_d = ins.m_INS.pitch_d;
    tmOut.imuTM.yaw_d = ins.m_INS.yaw_d;
    tmOut.gpsTM.timeStamp_s = gps.m_GPS.timeStamp_s;
    tmOut.gpsTM.latG_d = gps.m_GPS.lla_ddft.latG_d;
    tmOut.gpsTM.lon_d = gps.m_GPS.lla_ddft.lon_d;
    tmOut.gpsTM.HAE_ft = gps.m_GPS.lla_ddft.hae_ft;
    tmOut.gpsTM.vECEF_X_fps = gps.m_vECEF.x_fps;
    tmOut.gpsTM.vECEF_Y_fps = gps.m_vECEF.y_fps;
    tmOut.gpsTM.vECEF_Z_fps = gps.m_vECEF.z_fps;
    tmOut.gpsTM.fixQual = gps.m_GPS.fixQuality;
    tmOut.gpsTM.nSatellites = gps.m_GPS.nSatellites;
    tmOut.gpsTM.hdop = gps.m_GPS.hdop;
    tmOut.gpsTM.pdop = gps.m_GPS.pdop;
    tmOut.gpsTM.vdop = gps.m_GPS.vdop;
    tmOut.insTM.latG_d = ins.m_INS.latG_d;
    tmOut.insTM.lon_d = ins.m_INS.lon_d;
    tmOut.insTM.hae_ft = ins.m_INS.hae_ft;
    tmOut.insTM.vN_fps = ins.m_INS.vN_fps;
    tmOut.insTM.vE_fps = ins.m_INS.vE_fps;
    tmOut.insTM.vD_fps = ins.m_INS.vD_fps;
    tmOut.insTM.roll_d = ins.m_INS.roll_d;
    tmOut.insTM.pitch_d = ins.m_INS.pitch_d;
    tmOut.insTM.yaw_d = ins.m_INS.yaw_d;
    tmOut.gdcTM.pbC_dps = gdc.m_GDC.rollRateCmd_dps;
    tmOut.gdcTM.nyC_B_fps2 = gdc.m_GDC.nyCmd_B_fps2;
    tmOut.gdcTM.nzC_B_fps2 = gdc.m_GDC.nzCmd_B_fps2;
    tmOut.gdcTM.pwrCmd_pct = gdc.m_GDC.throttleCmd_pct;
    tmOut.aptTM.rollIntegralError = apt.m_APT.rollIntegralError;
    tmOut.aptTM.pitchIntegralError = apt.m_APT.pitchIntegralError;
    tmOut.aptTM.yawIntegralError = apt.m_APT.yawIntegralError;
    for (size_t ii = 0; ii < sizeof(apt.m_APT.effectorCmd) / sizeof(apt.m_APT.effectorCmd[0]); ii++)
    {
        tmOut.aptTM.effectorCmd[ii] = apt.m_APT.effectorCmd[ii];
    }
    tmOut.crc = calculateCRC(reinterpret_cast<uint8_t *>(&tmOut), sizeof(tmOut) - sizeof(tmOut.crc));
    serialPort.write(reinterpret_cast<uint8_t *>(&tmOut), sizeof(struct busTM));
};

uint16_t calculateCRC(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 2; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++)
        {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}
