"""
HMC5883L 3-Axis Magnetic Sensor CircuitPython I2C Driver

https://github.com/owings1/hmc5883l_circuitpython

* Author: Doug Owings
* License: MIT License

Copyright (C) 2026 Doug Owings. All rights reserved.

Permission is hereby granted, free of charge, to any person obtaining
a copy of this software and associated documentation files (the
"Software"), to deal in the Software without restriction, including
without limitation the rights to use, copy, modify, merge, publish,
distribute, sublicense, and/or sell copies of the Software, and to
permit persons to whom the Software is furnished to do so, subject to
the following conditions:

The above copyright notice and this permission notice shall be
included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
======================================================================

Dependencies:

* Adafruit's Bus Device library:
  https://github.com/adafruit/Adafruit_CircuitPython_BusDevice

* Adafruit's Register library:
  https://github.com/adafruit/Adafruit_CircuitPython_Register

Resources:

* Hardware Datasheet:
  https://cdn-shop.adafruit.com/datasheets/HMC5883L_3-Axis_Digital_Compass_IC.pdf

* Adafruit CircuitPython:
  https://circuitpython.org/downloads
"""
from __future__ import annotations

import struct
import supervisor

from adafruit_bus_device.i2c_device import I2CDevice
from adafruit_register.i2c_bits import ROBits, RWBits
from adafruit_register.i2c_struct import ROUnaryStruct
from micropython import const

try:
  from busio import I2C
except ImportError:
  pass

__version__ = '0.0.4'
__repo__ = 'https://github.com/owings1/hmc5883l_circuitpython'

HMC5883L_DEFAULT_ADDRESS = const(0x1E)
HMC5883L_CHIP_ID = const(b'H43')

# Number of samples averaged (1 to 8) per measurement output
SAMPLES_1 = const(0x00) # Default
SAMPLES_2 = const(0x01)
SAMPLES_4 = const(0x02)
SAMPLES_8 = const(0x03)
# Output Data Rate
ODR__75HZ = const(0x00) # 0.75Hz
ODR_1_5HZ = const(0x01) # 1.5Hz
ODR_3HZ = const(0x02)
ODR_7_5HZ = const(0x03)
ODR_15HZ = const(0x04) # Default
ODR_30HZ = const(0x05)
ODR_75HZ = const(0x06)
# Measurement Mode/Bias
BIAS_NONE = const(0x00) # Default
BIAS_POS = const(0x01)
BIAS_NEG = const(0x02)

# Range/Gain
RANGE__88G = const(0x00) # 1370 LSB/Gauss
RANGE_1_3G = const(0x01) # 1090 LSB/Gauss (Default)
RANGE_1_9G = const(0x02) # 820 LSB/Gauss
RANGE_2_5G = const(0x03) # 660 LSB/Gauss
RANGE_4_0G = const(0x04) # 440 LSB/Gauss
RANGE_4_7G = const(0x05) # 390 LSB/Gauss
RANGE_5_6G = const(0x06) # 330 LSB/Gauss
RANGE_8_1G = const(0x07) # 230 LSB/Gauss
# LSB/Gauss mapping for range indices 0-7
GAIN_VALUES = const((1370, 1090, 820, 660, 440, 390, 330, 230))

# Mode
MODE_CONTINUOUS = const(0x00)
MODE_SINGLE = const(0x01)
MODE_IDLE = const(0x03)

_CONFA_REGISTER = const(0x00)
_CONFB_REGISTER = const(0x01)
_MODE_REGISTER = const(0x02)
_DATA_REGISTER = const(0x03)
_STATUS_REGISTER = const(0x09)
_ID_REGISTER = const(0x0A)

STATUS_DRDY_BIT = const(0x00)
STATUS_DLOCK_BIT = const(0x01)
MODE_LOWEST_BIT = const(0x00)
CONFB_RANGE_LOWEST_BIT = const(0x05)
CONFA_BIAS_LOWEST_BIT = const(0x00)
CONFA_ODR_LOWEST_BIT = const(0x02)
CONFA_SAMPLES_LOWEST_BIT = const(0x05)

_DATA_FORMAT = const('>3h')
_CHANNEL_OVERFLOW = const(b'\xf0\x00') # -4096

# Self-Test Group
FLAG_ST_ACTIVE = const(0x01) # Test is running
FLAG_ST_FAILED = const(0x02) # Last test failed specs
FLAG_ST_RAN = const(0x04) # A test has been run
FLAG_ST_COUNT_MASK = const(0b11000) # Bits 3-4
_ST_COUNT_LOWEST_BIT = const(0x03)
_ST_MAX_ATTEMPTS = const(3) # Bail out after 3 tries
_ST_SPEC_FLOOR = const(243)
_ST_SPEC_CEIL = const(575)
_ST_DELAYMS = const(30)
# User Group
FLAG_OVERFLOW = const(0x20)
FLAG_CALIBRATED = const(0x40)
_FLAGS_IDX = const(0x07)
_SAVED_IDX = const(0x08)
_CALIB_IDX = const(0x0B)

class HMC5883L:
  samples = RWBits(2, _CONFA_REGISTER, CONFA_SAMPLES_LOWEST_BIT)
  odr = RWBits(3, _CONFA_REGISTER, CONFA_ODR_LOWEST_BIT)
  bias = RWBits(2, _CONFA_REGISTER, CONFA_BIAS_LOWEST_BIT)
  range = RWBits(3, _CONFB_REGISTER, CONFB_RANGE_LOWEST_BIT)
  mode = RWBits(2, _MODE_REGISTER, MODE_LOWEST_BIT)
  data_ready = ROBits(1, _STATUS_REGISTER, STATUS_DRDY_BIT)
  data_lock = ROBits(1, _STATUS_REGISTER, STATUS_DLOCK_BIT)
  chip_id = ROUnaryStruct(_ID_REGISTER, '>3s')

  def __init__(self, i2c: I2C, address: int = HMC5883L_DEFAULT_ADDRESS, verify: bool = True) -> None:
    self.i2c_device = I2CDevice(i2c, address)
    # Buffer: [1 Reg] + [6 Data] + [1 Flags] + [3 Saved] + [12 Calibration] = 23 bytes
    self.buf = bytearray(23)
    mv = memoryview(self.buf)
    self._raw_slices = (mv[1:3], mv[3:5], mv[5:7])
    self.buf[0] = _DATA_REGISTER
    self.calibration = None
    if verify:
      self.verify()
    self.setup()

  def verify(self) -> None:
    if self.chip_id != HMC5883L_CHIP_ID:
      raise RuntimeError('Failed to find HMC5883L. Check address or chip type.')

  def setup(self) -> None:
    self.samples = SAMPLES_8
    self.odr = ODR_15HZ
    self.range = RANGE_1_3G
    self.bias = BIAS_NONE
    self.mode = MODE_CONTINUOUS

  @property
  def magnetic(self) -> tuple[float, float, float]:
    """
    The measurement values (X, Y, Z) in Gauss units with calibration
    offsets applied.
    """
    s = 1 / self.gain
    raw = self._magnetic_raw
    offset, scale = self.calibration
    return (
      (raw[0] * s - offset[0]) * scale[0],
      (raw[1] * s - offset[1]) * scale[1],
      (raw[2] * s - offset[2]) * scale[2])

  @property
  def _magnetic_raw(self) -> tuple[int, int, int]:
    """
    Performs a hardware read and returns the raw magnetic counts 
    mapped to standard (X, Y, Z) coordinates. 
    """
    self._read()
    # HMC registers are X, Z, Y. We unpack and reorder to X, Y, Z.
    raw = struct.unpack_from(_DATA_FORMAT, self.buf, 1)
    return raw[0], raw[2], raw[1]

  @property
  def gain(self) -> int:
    """
    LSB/Gauss value for range index (0-7).
    """
    return GAIN_VALUES[self.range]

  @property
  def overflow(self) -> bool:
    """
    Indicates if the magnetic field was too strong for the current range 
    setting. If True, the measurement is 'clipped' at -4096 and should 
    be ignored. Consider increasing the sensor range if this persists.
    """
    return bool(self.flags & FLAG_OVERFLOW)

  @property
  def flags(self) -> int:
    return self.buf[_FLAGS_IDX]

  @property
  def selftest_active(self) -> bool:
    if self.flags & FLAG_ST_ACTIVE:
      # Call _read() to allow the state to advance.
      self._read()
    return bool(self.flags & FLAG_ST_ACTIVE)

  @property
  def selftest_failed(self) -> bool:
    """
    True if the diagnostic test detected values outside of factory specs.
    """
    return bool(self.flags & FLAG_ST_FAILED)

  @property
  def selftest_passed(self) -> bool:
    """
    True if a self-test has run and did not fail.
    """
    return bool(self.flags & FLAG_ST_RAN and not self.flags & FLAG_ST_FAILED)

  @property
  def calibrated(self) -> bool:
    """
    True if the calibration data has been set.
    """
    return bool(self.flags & FLAG_CALIBRATED)

  @property
  def calibration(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """
    The current calibration data as ((off_x, off_y, off_z), (scale_x, scale_y, scale_z)).
    Use this to save/restore calibration without re-running min/max routines.
    """
    return (self.offset, self.scale)

  @calibration.setter
  def calibration(self, data: tuple[tuple[float, float, float], tuple[float, float, float]]|None) -> None:
    if data is None:
      struct.pack_into('>6e', self.buf, _CALIB_IDX, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0)
      self.buf[_FLAGS_IDX] &= ~FLAG_CALIBRATED
    else:
      offset, scale = data
      struct.pack_into('>6e', self.buf, _CALIB_IDX, *offset, *scale)
      self.buf[_FLAGS_IDX] |= FLAG_CALIBRATED

  @property
  def offset(self) -> tuple[float, float, float]:
    return struct.unpack_from('>3e', self.buf, _CALIB_IDX)

  @property
  def scale(self) -> tuple[float, float, float]:
    return struct.unpack_from('>3e', self.buf, _CALIB_IDX+6)

  def calibrate(self, xmin: float, xmax: float, ymin: float, ymax: float, zmin: float, zmax: float) -> None:
    """
    Corrects for local magnetic interference (metal, batteries) using 
    the minimum and maximum Gauss values observed while rotating the 
    sensor through all possible orientations.
    """
    # 1. Hard-Iron Offset: The center of the sphere
    offset = (
      (xmax + xmin) / 2,
      (ymax + ymin) / 2,
      (zmax + zmin) / 2)
    # 2. Soft-Iron Scale: Makes the sphere perfectly round
    # Calculate the range (width) of each axis
    dx, dy, dz = (xmax - xmin), (ymax - ymin), (zmax - zmin)
    if dx <= 0 or dy <= 0 or dz <= 0:
      raise ValueError('Non-positive axis width')
    avg_d = (dx + dy + dz) / 3
    scale = (avg_d / dx, avg_d / dy, avg_d / dz)
    self.calibration = offset, scale

  def selftest_start(self) -> None:
    """
    Enters self-test mode. This is non-blocking, and will take approximately 30ms
    to complete.

    Blocking example::

      sensor.selftest_start()
      time.sleep(0.03)
      while sensor.selftest_active:
        time.sleep(0.001)
      if sensor.selftest_passed:
        print('self-test passed')
      else:
        print('self-test failed')
    """
    if self.flags & FLAG_ST_ACTIVE:
      # We are already running the self-test. Prevent overwriting our
      # saved config.
      raise RuntimeError('Self-test already running')
    # Save config
    with self.i2c_device as device:
      device.write_then_readinto(
        _CONFA_REGISTER.to_bytes(),
        self.buf,
        in_start=_SAVED_IDX,
        in_end=_SAVED_IDX+3)
    # Apply Test Settings: 75Hz ODR, GN=5 Range, Positive Bias
    self.odr = ODR_75HZ
    self.range = RANGE_4_7G
    self.bias = BIAS_POS
    self.mode = MODE_CONTINUOUS
    # Set state
    self.buf[_FLAGS_IDX] |= FLAG_ST_ACTIVE
    self.buf[_FLAGS_IDX] &= ~FLAG_ST_COUNT_MASK
    self._st_started_at = supervisor.ticks_ms()

  def _read(self) -> None:
    """
    Refreshes the internal buffer via I2C. Checks data_ready before reading.
    If a self-test is active, advances state.
    """
    if not self.data_ready:
      return
    with self.i2c_device as device:
      device.write_then_readinto(
        self.buf,
        self.buf,
        out_end=1,
        in_start=1,
        in_end=7)
    if _CHANNEL_OVERFLOW in self._raw_slices:
      self.buf[_FLAGS_IDX] |= FLAG_OVERFLOW
    else:
      self.buf[_FLAGS_IDX] &= ~FLAG_OVERFLOW
    # Self-Test State
    if self.flags & FLAG_ST_ACTIVE:
      if supervisor.ticks_ms() - self._st_started_at < _ST_DELAYMS:
        return
      if self.flags & FLAG_OVERFLOW:
        # Increment attempts counter
        attempts = (self.flags & FLAG_ST_COUNT_MASK) >> _ST_COUNT_LOWEST_BIT
        attempts += 1
        if attempts <= _ST_MAX_ATTEMPTS:
          # Update the counter
          self.buf[_FLAGS_IDX] = (
            (self.flags & ~FLAG_ST_COUNT_MASK) |
            (attempts << _ST_COUNT_LOWEST_BIT))
          return
        # Timeout/Saturation Lock
        self.buf[_FLAGS_IDX] |= FLAG_ST_FAILED
      else:
        # Validate readings
        raw = struct.unpack_from(_DATA_FORMAT, self.buf, 1)
        if all(_ST_SPEC_FLOOR <= v <= _ST_SPEC_CEIL for v in raw):
          self.buf[_FLAGS_IDX] &= ~FLAG_ST_FAILED
        else:
          self.buf[_FLAGS_IDX] |= FLAG_ST_FAILED
      # Restore the saved config registers
      with self.i2c_device as device:
        device.write(struct.pack(
          '4B',
          _CONFA_REGISTER,
          self.buf[_SAVED_IDX],
          self.buf[_SAVED_IDX+1],
          self.buf[_SAVED_IDX+2]))
      # Update state
      self.buf[_FLAGS_IDX] |= FLAG_ST_RAN
      self.buf[_FLAGS_IDX] &= ~FLAG_ST_ACTIVE
      del self._st_started_at

  # Memory optimizations
  del odr.buffer
  odr.buffer = samples.buffer
  del bias.buffer
  bias.buffer = samples.buffer
  del data_lock.buffer
  data_lock.buffer = data_ready.buffer
