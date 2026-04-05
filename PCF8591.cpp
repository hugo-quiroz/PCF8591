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

const uint8_t PCF8591_MAX_MODE = 3;
const uint8_t PCF8591_MAX_CHANNEL = 3;

namespace
{
Status_t toDriverStatus(Status_t status)
{
  switch(status)
  {
    case Status_t::OK:
    case Status_t::NULL_POINTER:
    case Status_t::BUSY:
    case Status_t::DEVICE_DRIVER_ERROR:
    case Status_t::REQUEST_FAILED:
    case Status_t::OUT_OF_BOUNDS:
    case Status_t::TIMEOUT:
    case Status_t::OS_ERROR:
    case Status_t::QUEUE_FAIL:
    case Status_t::QUEUE_FULL:
    case Status_t::NOTIFY_TIMEOUT:
    case Status_t::REINIT_ERROR:
    case Status_t::STACK_SIZE_TOO_SMALL:
    case Status_t::ISR_ERROR:
    case Status_t::HAL_ERROR:
    case Status_t::MEMCMP_FAIL:
    case Status_t::UNKNOWN:
      return status;

    case Status_t::NUM_STATUS_CODES:
    default:
      return Status_t::DEVICE_DRIVER_ERROR;
  }
}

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


PCF8591::PCF8591(uint8_t address, I2CBus &i2cBus)
  : DACDevice(address),
    I2CDevice(&i2cBus),
    _address(address),
    _control(0),
    _dac(0),
    _adc{0, 0, 0, 0},
    _error(Status_t::OK)
{
}


bool PCF8591::begin(uint8_t val)
{
  if (_error != Status_t::OK)
  {
    return false;
  }

  if ((_address < 0x48) || (_address > 0x4F))
  {
    _error = Status_t::OUT_OF_BOUNDS;
    return false;
  }
  if (!isConnected()) return false;
  write(val);
  return true;
}


bool PCF8591::isConnected()
{
  I2CTransfer_t transfer = makeTransfer(
    nullptr,
    0,
    _address,
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(transfer);
  _error = toDriverStatus(status);
  return (status == Status_t::OK);
}


uint8_t PCF8591::getAddress()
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


uint8_t PCF8591::read(uint8_t channel, uint8_t mode)
{
  //  verify parameters
  if (mode > PCF8591_MAX_MODE)
  {
    _error = Status_t::OUT_OF_BOUNDS;
    return 0;
  }

  //  clear all except flags
  _control &= 0b01000100;
  //  set mode bits
  _control |= (mode << 4);

  //  handle error flag for all 4 channel errors at once.
  _error = Status_t::OUT_OF_BOUNDS;
  switch(mode)
  {
    case PCF8591_FOUR_SINGLE_CHANNEL:
      if (channel > 3) return 0;
      break;
    case PCF8591_THREE_DIFFERENTIAL:
      if (channel > 2) return 0;
      break;
    case PCF8591_MIXED:
      if (channel > 2) return 0;
      break;
    case PCF8591_TWO_DIFFERENTIAL:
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
    _address,
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(writeTransfer);
  _error = toDriverStatus(status);
  if (status != Status_t::OK)
  {
    return 0;
  }

  uint8_t readBuffer[2] = {0, 0};
  I2CTransfer_t readTransfer = makeTransfer(
    readBuffer,
    2,
    _address,
    0,
    true,
    I2CTransferAckType_t::MASTER_LAST_NACK);

  status = I2CDevice::read(readTransfer);
  if (status != Status_t::OK)
  {
    _error = toDriverStatus(status);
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
    _address,
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(writeTransfer);
  _error = toDriverStatus(status);
  if (status != Status_t::OK)
  {
    disableINCR();
    return _error;
  }

  uint8_t readBuffer[5] = {0, 0, 0, 0, 0};
  I2CTransfer_t readTransfer = makeTransfer(
    readBuffer,
    5,
    _address,
    0,
    true,
    I2CTransferAckType_t::MASTER_LAST_NACK);

  status = I2CDevice::read(readTransfer);
  if (status != Status_t::OK)
  {
    _error = toDriverStatus(status);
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
  int8_t v = read(0, 3);
  return v;
}


int PCF8591::readComparator_23()
{
  int8_t v = read(1, 3);
  return v;
}


int PCF8591::readComparator_03()
{
  int8_t v = read(0, 1);
  return v;
}


int PCF8591::readComparator_13()
{
  int8_t v = read(1, 1);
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
bool PCF8591::write(uint8_t value)
{
  uint8_t buffer[2] = {_control, value};
  I2CTransfer_t transfer = makeTransfer(
    buffer,
    2,
    _address,
    0,
    false,
    I2CTransferAckType_t::MASTER_ACK);

  Status_t status = I2CDevice::write(transfer);
  _error = toDriverStatus(status);
  if (status != Status_t::OK)
  {
    return false;
  }
  _dac = value;
  return true;
}


Status_t PCF8591::writeChannel(size_t channelIndex, uint16_t value)
{
  if (channelIndex != 0)
  {
    _error = Status_t::OUT_OF_BOUNDS;
    return Status_t::OUT_OF_BOUNDS;
  }

  return write(static_cast<uint8_t>(value & 0xFFU)) ? Status_t::OK : Status_t::DEVICE_DRIVER_ERROR;
}


uint8_t PCF8591::lastWrite()
{
  return _dac;
}


//////////////////////////////////////////////////////////
//
//  ERROR HANDLING
//
Status_t PCF8591::lastError()
{
  Status_t e = _error;
  _error = Status_t::OK;
  return e;
}


//  -- END OF FILE --

