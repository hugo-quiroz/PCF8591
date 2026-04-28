//
//    FILE: PCF8591.cpp
//  AUTHOR: Rob Tillaart
//    DATE: 2020-03-12
// VERSION: 0.4.1
// PURPOSE: Arduino Library for PCF8591 I2C 4 channel 8 bit ADC + 1 channel 8 bit DAC.
//     URL: https://github.com/RobTillaart/PCF8591


#include "PCF8591.hpp"


//  INTERNAL USE
const uint8_t PCF8591_DAC_FLAG = 0x40;
const uint8_t PCF8591_INCR_FLAG = 0x04;


const uint8_t PCF8591_MAX_CHANNEL = 3;

namespace
{


I2CTransfer_t makeTransfer(
  uint8_t *data,
  size_t size,
  uint8_t devAddr,
  uint8_t regAddr,
  bool ackEn,
  I2CTransferAckType_t ackType)
{
  I2CTransfer_t transfer{};
  transfer.data = data;
  transfer.size = size;
  transfer.devAddr = devAddr;
  transfer.regAddr = regAddr;
  transfer.ackEn = ackEn;
  transfer.ackType = ackType;
  return transfer;
}

}


PCF8591::PCF8591(PCF8591Address address, I2CBus &i2cBus)
  : DACDevice(static_cast<uint8_t>(address)),
    I2CDevice(&i2cBus),
    _address(address),
    _control(0),
    _dac(0),
    _adc{0, 0, 0, 0},
    _error(Status_t::OK)
{
}

PCF8591::~PCF8591()
{
  /* perform any necessary cleanup here */
}


Status_t PCF8591::begin(uint8_t val)
{
  Status_t status = Status_t::OK;

  if (_error != Status_t::OK)
  {
    status = _error;
  }

  if (status == Status_t::OK
      && !isConnected())
  {
    status = Status_t::DEVICE_DRIVER_ERROR;
  }

  if (status == Status_t::OK)
  {
    status = write(val);
  }

  return status;
}


bool PCF8591::isConnected()
{
  uint8_t control = _control;

  I2CTransfer_t transfer = makeTransfer(
    &control,
    1,
    static_cast<uint8_t>(_address),
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(transfer);
  _error = status;
  return (status == Status_t::OK);
}

PCF8591Address PCF8591::getAddress()
{
  return _address;
}


//////////////////////////////////////////////////////////
//
//  ADC PART
//
void PCF8591::enableINCR()
{
  _control |= PCF8591_INCR_FLAG;
}


void PCF8591::disableINCR()
{
  _control &= ~PCF8591_INCR_FLAG;
}


bool PCF8591::isINCREnabled()
{
  return ((_control & PCF8591_INCR_FLAG) > 0);
}

//!TODO: refactor to return Status_t
uint8_t PCF8591::read(uint8_t channel, PCF8591Mode mode)
{
  //  verify parameters
  if (static_cast<uint8_t>(mode) > static_cast<uint8_t>(PCF8591Mode::MAX_MODE))
  {
    _error = Status_t::OUT_OF_BOUNDS;
    return 0;
  }

  //  clear all except flags
  _control &= 0b01000100;
  //  set mode bits
  _control |= (static_cast<uint8_t>(mode) << 4);

  //  handle error flag for all 4 channel errors at once.
  _error = Status_t::OUT_OF_BOUNDS;
  switch(mode)
  {
    case PCF8591Mode::FOUR_SINGLE_CHANNEL:
      if (channel > 3) return 0;
      break;
    case PCF8591Mode::THREE_DIFFERENTIAL:
      if (channel > 2) return 0;
      break;
    case PCF8591Mode::MIXED:
      if (channel > 2) return 0;
      break;
    case PCF8591Mode::TWO_DIFFERENTIAL:
      if (channel > 1) return 0;
      break;
    default:
      return 0;
  }
  //  set channel bits
  _control |= channel;
  //  reset error flag.
  _error = Status_t::OK;

  //  NOTE: one must read two values to get an up to date value.
  //        Page 8 datasheet.
  uint8_t control = _control;
  I2CTransfer_t writeTransfer = makeTransfer(
    &control,
    1,
    static_cast<uint8_t>(_address),
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(writeTransfer);
  _error = status;
  if (status != Status_t::OK)
  {
    return 0;
  }

  uint8_t readBuffer[2] = {0, 0};
  I2CTransfer_t readTransfer = makeTransfer(
    readBuffer,
    2,
    static_cast<uint8_t>(_address),
    0,
    true,
    I2CTransferAckType_t::MASTER_LAST_NACK);

  status = I2CDevice::read(readTransfer);
  if (status != Status_t::OK)
  {
    _error = status;
    //  return last known value
    return _adc[channel];
  }

  _adc[channel] = readBuffer[1];
  return _adc[channel];
}


Status_t PCF8591::read4()
{
  //  clear all except flags
  //  MODE == PCF8591_FOUR_SINGLE_CHANNEL.
  _control &= 0b01000100;
  uint8_t channel = 0;
  _control |= channel;

  enableINCR();
  uint8_t control = _control;
  I2CTransfer_t writeTransfer = makeTransfer(
    &control,
    1,
    static_cast<uint8_t>(_address),
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(writeTransfer);
  _error = status;
  if (status != Status_t::OK)
  {
    disableINCR();
    return _error;
  }

  uint8_t readBuffer[5] = {0, 0, 0, 0, 0};
  I2CTransfer_t readTransfer = makeTransfer(
    readBuffer,
    5,
    static_cast<uint8_t>(_address),
    0,
    true,
    I2CTransferAckType_t::MASTER_LAST_NACK);

  status = I2CDevice::read(readTransfer);
  if (status != Status_t::OK)
  {
    _error = status;
    disableINCR();
    return _error;
  }

  for (uint8_t i = 0; i < 4; i++)
  {
    _adc[i] = readBuffer[i + 1];
  }
  _error = Status_t::OK;
  disableINCR();
  return _error;
}


uint8_t PCF8591::lastRead(uint8_t channel)
{
  if (channel > PCF8591_MAX_CHANNEL)
  {
    _error = Status_t::OUT_OF_BOUNDS;
    return 0;
  }
  return _adc[channel];
}


//  comparator calls need testing.
int PCF8591::readComparator_01()
{
  int8_t v = read(0, PCF8591Mode::TWO_DIFFERENTIAL);
  return v;
}


int PCF8591::readComparator_23()
{
  int8_t v = read(1, PCF8591Mode::TWO_DIFFERENTIAL);
  return v;
}


int PCF8591::readComparator_03()
{
  int8_t v = read(0, PCF8591Mode::THREE_DIFFERENTIAL);
  return v;
}


int PCF8591::readComparator_13()
{
  int8_t v = read(1, PCF8591Mode::THREE_DIFFERENTIAL);
  return v;
}


//////////////////////////////////////////////////////////
//
//  DAC PART
//
void PCF8591::enableDAC()
{
  _control |= PCF8591_DAC_FLAG;
}


void PCF8591::disableDAC()
{
  _control &= ~PCF8591_DAC_FLAG;
}


bool PCF8591::isDACEnabled()
{
  return ((_control & PCF8591_DAC_FLAG) > 0);
}


//////////////////////////////////////////////////////////
//
//  WRITE
//
Status_t PCF8591::write(uint8_t value)
{
  Status_t status = Status_t::OK;

  uint8_t buffer[2] = {_control, value};

  I2CTransfer_t transfer = makeTransfer(
    buffer,
    2,
    static_cast<uint8_t>(_address),
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  status = I2CDevice::write(transfer);

  if (status == Status_t::OK)
  {
    _dac = value;  
  }
  else
  {
    _error = status;
  }
  

  return status;
}


uint8_t PCF8591::lastWrite()
{
  /* return latest dac write value */
  return _dac;
}


//////////////////////////////////////////////////////////
//
//  ERROR HANDLING
//
Status_t PCF8591::lastError()
{
  Status_t e = _error;
  /* clear and return latest error */
  _error = Status_t::OK;
  return e;
}


//  -- END OF FILE --

