#pragma once
//
//    FILE: PCF8591.h
//  AUTHOR: Rob Tillaart
//    DATE: 2020-03-12
// VERSION: 0.4.1
// PURPOSE: Arduino Library for PCF8591 I2C 4 channel 8 bit ADC + 1 channel 8 bit DAC.
//     URL: https://github.com/RobTillaart/PCF8591

#include "dacDevice.hpp"
#include "i2c_device.hpp"


#define PCF8591_LIB_VERSION                 ("0.4.1")



//  MODE 
//  datasheet figure 4 page 6
enum class PCF8591Mode : uint8_t
{
  FOUR_SINGLE_CHANNEL = 0x00,  // default
  THREE_DIFFERENTIAL  = 0x01,
  MIXED               = 0x02,
  TWO_DIFFERENTIAL    = 0x03,
  MAX_MODE            = TWO_DIFFERENTIAL,
};

enum class PCF8591Address : uint8_t
{
  DEVICE_1 = 0x48,
  DEVICE_2 = 0x49,
  DEVICE_3 = 0x4A,
  DEVICE_4 = 0x4B,
  DEVICE_5 = 0x4C,
  DEVICE_6 = 0x4D,
  DEVICE_7 = 0x4E,
  DEVICE_8 = 0x4F,
};

class PCF8591 : public DACDevice, public I2CDevice
{
public:
  PCF8591(PCF8591Address address, I2CBus &i2cBus);
  ~PCF8591();

  //       set initial value for DAC, default 0
  Status_t begin(uint8_t value = 0);
  bool     isConnected();
  PCF8591Address  getAddress();


  //       ADC PART
  //       auto increment not tested ==> use with care!
  void     enableINCR();
  void     disableINCR();
  bool     isINCREnabled();

  //       read() returns the value.
  //       default mode = PCF8591Mode::FOUR_SINGLE_CHANNEL
  uint8_t  read(uint8_t channel, PCF8591Mode mode = PCF8591Mode::FOUR_SINGLE_CHANNEL);
  //       reads 4 ADC channels and returns operation status.
  Status_t read4();
  //       access the 4 channels read with read4()
  uint8_t  lastRead(uint8_t channel);

  //       datasheet par 8.2 figure 4
  //       not for PCF8591_MIXED mode.
  //       comparator calls need testing.
  int      readComparator_01();  //  channel 0  mode 3
  int      readComparator_23();  //  channel 1  mode 3
  int      readComparator_03();  //  channel 0  mode 1
  int      readComparator_13();  //  channel 1  mode 1


  //       DAC PART
  void     enableDAC();
  void     disableDAC();
  bool     isDACEnabled();
  Status_t write(uint8_t value = 0);   //  returns true on success.
  uint8_t  lastWrite();                //  returns last successful write

  //       ERROR HANDLING
  Status_t lastError();


private:
  PCF8591Address  _address;
  uint8_t  _control;
  uint8_t  _dac;
  uint8_t  _adc[4];
  Status_t _error;
  
};


//  -- END OF FILE --

