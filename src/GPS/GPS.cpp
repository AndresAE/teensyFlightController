#include "GPS.h"

String sentence = "";

namespace
{
  void configureLowPass(Filter &filter, double cutoff_Hz)
  {
    const double cutoff_radps =
        2.0 * common::Conversions::_PI * cutoff_Hz;
    filter.num[0] = cutoff_radps;
    filter.den[0] = cutoff_radps;
    filter.den[1] = 1.0;
    filter.init();
    filter.resetHist(0.0);
  }
}

GPS::GPS(int sampleRate_Hz)
    : sampleRate_Hz(sampleRate_Hz), gpsParams(cfg.getGpsParams()),
      _filterVx(sampleRate_Hz), _filterVy(sampleRate_Hz), _filterVz(sampleRate_Hz)
{
  dt_s = 1 / static_cast<double>(sampleRate_Hz);
}

void GPS::begin()
{
  Serial3.begin(gpsParams.gps_baud);
  while (!Serial3)
  {
  }; // Wait for serial

  configureLowPass(_filterVx, gpsParams.cutoff_Hz);
  configureLowPass(_filterVy, gpsParams.cutoff_Hz);
  configureLowPass(_filterVz, gpsParams.cutoff_Hz);

  sendUBX(UBX_DISABLE_GLL, sizeof(UBX_DISABLE_GLL));
  sendUBX(UBX_ENABLE_GSA, sizeof(UBX_ENABLE_GSA));
  sendUBX(UBX_DISABLE_GSV, sizeof(UBX_DISABLE_GSV));
  sendUBX(UBX_DISABLE_RMC, sizeof(UBX_DISABLE_RMC));
  sendUBX(UBX_DISABLE_VTG, sizeof(UBX_DISABLE_VTG));

  sendUBX(UBX_ENABLE_GGA, sizeof(UBX_ENABLE_GGA));
  sendUBX(UBX_RATE_5HZ, sizeof(UBX_RATE_5HZ));
  sendUBX(UBX_SAVE, sizeof(UBX_SAVE));

  delay(gpsParams.boot_time_ms);

  processInputs();
  _ecef_prev[0] = m_GPS.ecef_ft.x_ft;
  _ecef_prev[1] = m_GPS.ecef_ft.y_ft;
  _ecef_prev[2] = m_GPS.ecef_ft.z_ft;
  _timeStampPrev_s = m_GPS.timeStamp_s;
}

void GPS::step()
{
  _velocityValid_b = false;
  processInputs();
  gpsGood_b = (m_GPS.nSatellites >= gpsParams.min_satellites) && (m_GPS.hdop <= gpsParams.max_hdop);

  if (gpsGood_b && (m_GPS.timeStamp_s - _timeStampPrev_s) > 0.0)
  {
    m_vECEF.x_fps = _filterVx.step(
        (m_GPS.ecef_ft.x_ft - _ecef_prev[0]) / dt_s);
    m_vECEF.y_fps = _filterVy.step(
        (m_GPS.ecef_ft.y_ft - _ecef_prev[1]) / dt_s);
    m_vECEF.z_fps = _filterVz.step(
        (m_GPS.ecef_ft.z_ft - _ecef_prev[2]) / dt_s);
    _velocityValid_b = true;
  }
  _ecef_prev[0] = m_GPS.ecef_ft.x_ft;
  _ecef_prev[1] = m_GPS.ecef_ft.y_ft;
  _ecef_prev[2] = m_GPS.ecef_ft.z_ft;
  _timeStampPrev_s = m_GPS.timeStamp_s;
}

void GPS::processInputs()
{
  while (Serial3.available())
  {
    _c = Serial3.read();
    if (_c == '\n' || _c == '\r')
    {
      if (sentence.startsWith("$GNGGA"))
      {
        processGNGGA(sentence);
      }
      else if (sentence.startsWith("$GPGSA") || sentence.startsWith("$GNGSA"))
      {
        processGSA(sentence);
      }
      sentence = "";
    }
    else
    {
      sentence += _c;
    }
  }
}

void GPS::processGNGGA(String s)
{
  splitNMEA(s, _fields, 15);

  m_LLA = {
      convertToDecimalDegrees(_fields[2], _fields[3]),
      convertToDecimalDegrees(_fields[4], _fields[5]),
      V.m2ft(_fields[9].toFloat() + _fields[11].toFloat())};

  CMN::matrix lla{};
  lla.rows = 3;
  lla.cols = 1;
  lla.m[0][0] = m_LLA.latG_d;
  lla.m[1][0] = m_LLA.lon_d;
  lla.m[2][0] = m_LLA.hae_ft;
  const CMN::matrix ecef = E.lla2ecef(lla);
  m_ECEF = {ecef.m[0][0], ecef.m[1][0], ecef.m[2][0]};

  m_GPS.lla_ddft = m_LLA;
  m_GPS.ecef_ft = m_ECEF;
  m_GPS.vBE_E_fps = m_vECEF;
  m_GPS.timeStamp_s = _fields[1].toFloat();
  m_GPS.fixQuality = _fields[6].toInt();
  m_GPS.nSatellites = _fields[7].toInt();
  m_GPS.hdop = _fields[8].toFloat();
  m_GPS.velocityValid_b = _velocityValid_b;
}

void GPS::processGSA(String s)
{
  splitNMEA(s, _fields, 18);

  m_GPS.pdop = _fields[15].toFloat();
  m_GPS.hdop = _fields[16].toFloat();
  m_GPS.vdop = _fields[17].toFloat();
}

void GPS::splitNMEA(String s, String *fields, int maxFields)
{
  _index = 0;
  for (int i = 0; i < maxFields; i++)
  {
    int commaIndex = s.indexOf(',', _index);
    if (commaIndex == -1)
    {
      fields[i] = s.substring(_index);
      break;
    }
    fields[i] = s.substring(_index, commaIndex);
    _index = commaIndex + 1;
  }
}

double GPS::convertToDecimalDegrees(String raw, String dir)
{
  if (raw.length() < 6)
    return 0.0;
  _dotIndex = raw.indexOf('.');
  _degLength = _dotIndex - 2;
  _deg = raw.substring(0, _degLength).toFloat();
  _min = raw.substring(_degLength).toFloat();
  _decimal = _deg + V.arcmin2deg(_min);
  if (dir == "S" || dir == "W")
    _decimal *= -1;
  return _decimal;
}

void GPS::sendUBX(const uint8_t *msg, uint8_t len)
{
  for (uint8_t i = 0; i < len; i++)
  {
    Serial3.write(msg[i]);
  }
  Serial3.flush();
  delay(_sendUBXDelay_ms);
}
