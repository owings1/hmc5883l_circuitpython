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

from adafruit_bus_device.i2c_device import I2CDevice
from adafruit_register.i2c_bits import ROBits, RWBits
from micropython import const

try:
  from busio import I2C
except ImportError:
  pass

__version__ = '0.0.1'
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
_CHANNEL_OVERFLOW = const(b'\xf0\x00')

# Self-Test Group
FLAG_ST_ACTIVE = const(0x01) # Test is running
FLAG_ST_FAILED = const(0x02) # Last test failed specs
FLAG_ST_COUNT_MASK = const(0x70) # Bits 4, 5, 6 (gives us 0-7 attempts)
_ST_MAX_ATTEMPTS = const(2) # Bail out after 7 tries
_ST_SPEC_RANGE = range(243, 576)
# User Group
FLAG_CALIBRATED = const(0x80)
_FLAGS_IDX = const(0x07)
_SAVED_A_IDX = const(0x08)
# _SAVED_B_IDX = const(0x09)
# _SAVED_MODE_IDX = const(0x0A)

class HMC5883L:
  samples = RWBits(2, _CONFA_REGISTER, CONFA_SAMPLES_LOWEST_BIT)
  odr = RWBits(3, _CONFA_REGISTER, CONFA_ODR_LOWEST_BIT)
  range = RWBits(3, _CONFB_REGISTER, CONFB_RANGE_LOWEST_BIT)
  bias = RWBits(2, _CONFA_REGISTER, CONFA_BIAS_LOWEST_BIT)
  mode = RWBits(2, _MODE_REGISTER, MODE_LOWEST_BIT)
  data_ready = ROBits(1, _STATUS_REGISTER, STATUS_DRDY_BIT)
  data_lock = ROBits(1, _STATUS_REGISTER, STATUS_DLOCK_BIT)

  def __init__(self, i2c: I2C, address: int = HMC5883L_DEFAULT_ADDRESS, verify: bool = True) -> None:
    self.i2c_device = I2CDevice(i2c, address)
    # Buffer: [Reg] + [6 Data] + [Flags] + [Saved_A] + [Saved_B] + [Saved_Mode] = 11 bytes
    self.buf = bytearray(11)
    self.last_read_time = 0.0
    self.offset = (0.0, 0.0, 0.0)
    self.scale = (1.0, 1.0, 1.0)
    mv = memoryview(self.buf)
    self._raw_slices = (mv[1:3], mv[3:5], mv[5:7])
    self.buf[0] = _DATA_REGISTER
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
    s = 1 / GAIN_VALUES[self.range]
    raw = self.magnetic_raw
    return (
      (raw[0] * s - self.offset[0]) * self.scale[0],
      (raw[1] * s - self.offset[1]) * self.scale[1],
      (raw[2] * s - self.offset[2]) * self.scale[2])

  @property
  def magnetic_raw(self) -> tuple[int, int, int]:
    """
    Performs a hardware read and returns the raw magnetic counts 
    mapped to standard (X, Y, Z) coordinates. 
    """
    self._read()
    # HMC registers are X, Z, Y. We unpack and reorder to X, Y, Z.
    raw = struct.unpack_from(_DATA_FORMAT, self.buf, 1)
    return raw[0], raw[2], raw[1]

  @property
  def chip_id(self) -> bytes:
    buf = bytearray(1 + len(HMC5883L_CHIP_ID))
    buf[0] = _ID_REGISTER
    with self.i2c_device as device:
      device.write_then_readinto(buf, buf, out_end=1, in_start=1)
    return buf[1:]

  @property
  def gain(self) -> int:
    return GAIN_VALUES[self.range]

  @property
  def overflow(self) -> bool:
    """
    Indicates if the magnetic field was too strong for the current range 
    setting. If True, the measurement is 'clipped' at -4096 and should 
    be ignored. Consider increasing the sensor range if this persists.
    """
    return _CHANNEL_OVERFLOW in self._raw_slices

  @property
  def flags(self) -> int:
    return self.buf[_FLAGS_IDX]

  @property
  def selftest_active(self) -> bool:
    return bool(self.flags & FLAG_ST_ACTIVE)

  @property
  def selftest_failed(self) -> bool:
    """
    True if the background diagnostic test detected values outside 
    of factory specifications. Automatically clears once the test 
    finishes and results are verified.
    """
    return bool(self.flags & FLAG_ST_FAILED)

  @property
  def calibrated(self) -> bool:
    """
    True if the calibrate() method has been called with valid data.
    """
    return bool(self.flags & FLAG_CALIBRATED)

  @property
  def calibration(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """
    The current calibration state as ((off_x, off_y, off_z), (scale_x, scale_y, scale_z)).
    Use this to save/restore calibration without re-running min/max routines.
    """
    return (self.offset, self.scale)

  @calibration.setter
  def calibration(self, data: tuple[tuple[float, float, float], tuple[float, float, float]]) -> None:
    self.offset, self.scale = data
    self.buf[_FLAGS_IDX] |= FLAG_CALIBRATED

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
    if dx == 0 or dy == 0 or dz == 0:
      return
    avg_d = (dx + dy + dz) / 3
    scale = (avg_d / dx, avg_d / dy, avg_d / dz)
    self.calibration = offset, scale

  def selftest_start(self) -> None:
    """
    Enters self-test mode. Forces range to 4.7G (GN=5) and 
    sets the skip flag to ensure the first 'stale' read is ignored.

    This is non-blocking, ...
    """
    if self.flags & FLAG_ST_ACTIVE:
      # We are already running the self-test. Prevent overwriting our
      # saved config. Call _read() to allow the state to advance.
      self._read()
      return
    # 1. Capture current hardware state into our local buffer
    with self.i2c_device as device:
      # Read Config A (0x00) through Mode Config (0x02)
      device.write_then_readinto(
        b'\x00',
        self.buf,
        in_start=_SAVED_A_IDX,
        in_end=_SAVED_A_IDX+3)
    # 2. Apply Test Settings: 75Hz ODR, GN=5 Range, Positive Bias
    self.odr = ODR_75HZ
    self.range = RANGE_4_7G
    self.bias = BIAS_POS
    self.mode = MODE_CONTINUOUS
    # 3. Set Active and Reset Counter
    self.buf[_FLAGS_IDX] |= FLAG_ST_ACTIVE
    self.buf[_FLAGS_IDX] &= ~(FLAG_ST_FAILED | FLAG_ST_COUNT_MASK)

  def _read(self) -> None:
    """
    Refreshes the internal buffer via I2C. If a self-test is active, 
    it exits early if data is not yet latched (Ready bit is low) to 
    prevent evaluating stale pre-bias measurements.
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
    # Self-Test State
    if self.flags & FLAG_ST_ACTIVE:
      # 1. Increment the total attempts counter
      attempts = (self.flags & FLAG_ST_COUNT_MASK) >> 4
      attempts += 1
      # 2. Check for Timeout/Saturation Lock
      if attempts >= _ST_MAX_ATTEMPTS:
        self.buf[_FLAGS_IDX] |= FLAG_ST_FAILED
        self._restore_config() # Restore user ODR/Range
        self.buf[_FLAGS_IDX] &= ~(FLAG_ST_ACTIVE | FLAG_ST_COUNT_MASK)
        return
      # 3. Update the counter in the flags byte
      self.buf[_FLAGS_IDX] = (self.flags & ~FLAG_ST_COUNT_MASK) | (attempts << 4)
      # 4. Filter Check: Ignore saturation during the first few attempts
      if self.overflow:
        return
      # 5. Validation Phase: Only reached if not saturated and under attempt limit
      raw = struct.unpack_from(_DATA_FORMAT, self.buf, 1)
      if all(v in _ST_SPEC_RANGE for v in raw):
        self.buf[_FLAGS_IDX] &= ~FLAG_ST_FAILED
      else:
        self.buf[_FLAGS_IDX] |= FLAG_ST_FAILED
      # 6. Cleanup
      self._restore_config()
      self.buf[_FLAGS_IDX] &= ~FLAG_ST_ACTIVE

  def _restore_config(self):
      # Restore the saved config registers
      with self.i2c_device as device:
        device.write(struct.pack(
          '4B',
          _CONFA_REGISTER,
          self.buf[_SAVED_A_IDX],
          self.buf[_SAVED_A_IDX+1],
          self.buf[_SAVED_A_IDX+2]))
