////////////////////////////////////////////////////////////////////////////
//
//  This file is part of RTIMULib
//
//  Permission is hereby granted, free of charge, to any person obtaining a copy of
//  this software and associated documentation files (the "Software"), to deal in
//  the Software without restriction, including without limitation the rights to use,
//  copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the
//  Software, and to permit persons to whom the Software is furnished to do so,
//  subject to the following conditions:
//
//  The above copyright notice and this permission notice shall be included in all
//  copies or substantial portions of the Software.
//
//  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
//  INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
//  PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
//  HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
//  OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
//  SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#ifndef _RTHUMIDITYICM20948_H_
#define _RTHUMIDITYICM20948_H_

#include "RTHumidity.h"

class RTIMUSettings;

class RTHumidityICM20948 : public RTHumidity
{
public:
    RTHumidityICM20948(RTIMUSettings *settings);
    ~RTHumidityICM20948();

    virtual const char *humidityName() { return "ICM20948"; }
    virtual int humidityType() { return RTHUMIDITY_TYPE_ICM20948; }
    virtual bool humidityInit();
    virtual bool humidityRead(RTIMU_DATA& data);

private:
    unsigned char m_humidityAddr;                           // I2C address

    RTFLOAT m_temperature;                                  // the current temperature
    bool m_temperatureValid;

};

#endif // _RTHUMIDITYICM20948_H_

